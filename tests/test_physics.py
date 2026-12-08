"""Does the physics behave? Each test compares the simulation with elementary mechanics or with itself."""
import re

import mujoco
import numpy as np
import pytest

from control import Controller
from parts import hole_world, peg_cfg, place_parts
from world import World, build_xml, load_config

G = 9.81


def run(w, seconds, controller=None, each=None):
    for _ in range(int(round(seconds / w.m.opt.timestep))):
        if controller:
            controller.step()
        if each:
            each()
        mujoco.mj_step(w.m, w.d)


def place_peg(w, position, quat=(1, 0, 0, 0)):
    w.d.qpos[w.peg_q:w.peg_q + 7] = [*position, *quat]
    w.d.qvel[:] = 0
    mujoco.mj_forward(w.m, w.d)


def peg_speed(w):
    v = np.zeros(6)
    mujoco.mj_objectVelocity(w.m, w.d, mujoco.mjtObj.mjOBJ_BODY, w.peg, v, 0)
    return float(np.linalg.norm(v[3:]))


def test_free_fall(world):
    place_peg(world, (0.1, -0.9, 1.0))
    run(world, 0.3)
    expected = 1.0 - 0.5 * G * 0.3 ** 2
    assert world.d.xpos[world.peg][2] == pytest.approx(expected, abs=2e-3)
    assert peg_speed(world) == pytest.approx(G * 0.3, rel=0.01)


def test_peg_rests_on_table_with_its_weight(world):
    run(world, 2.0)
    deepest = min(world.d.contact[i].dist for i in range(world.d.ncon))
    assert peg_speed(world) < 1e-3
    assert deepest > -5e-4
    force, total = np.zeros(6), 0.0
    for i in range(world.d.ncon):
        c = world.d.contact[i]
        if world.peg in (world.m.geom_bodyid[c.geom1], world.m.geom_bodyid[c.geom2]):
            mujoco.mj_contactForce(world.m, world.d, i, force)
            total += force[0]
    assert total == pytest.approx(peg_cfg(world.cfg, world.cfg["parts"]["nominal_target"])["mass"] * G, rel=0.02)


@pytest.mark.parametrize("angle_deg, slides", [(25.0, False), (37.0, True)])
def test_coulomb_friction_on_a_slope(angle_deg, slides):
    """Table friction 0.6: a cube must stay below atan(0.6) = 31 deg and slide above it."""
    cfg = load_config()
    mu = cfg["static"]["table_friction"]
    cube = ('<body name="cube" pos="0.0 -0.9 0.0201"><freejoint name="cube_free"/>'
            '<geom type="box" size="0.02 0.02 0.02" mass="0.1" condim="4" friction="0.3 0.005 0.0001"/></body>')
    xml = re.sub(r"<keyframe>.*?</keyframe>", "", build_xml(cfg), flags=re.S)      # the cube changes qpos
    w = World(cfg, xml=xml.replace("<worldbody>", "<worldbody>\n" + cube, 1))
    a = np.radians(angle_deg)
    run(w, 0.3)
    b = w.ident(mujoco.mjtObj.mjOBJ_BODY, "cube")
    start = w.d.xpos[b].copy()
    w.m.opt.gravity[:] = [0.0, -G * np.sin(a), -G * np.cos(a)]       # tilting gravity = tilting the table
    run(w, 0.4)
    moved = abs(w.d.xpos[b][1] - start[1])
    if slides:
        assert moved == pytest.approx(0.5 * G * (np.sin(a) - mu * np.cos(a)) * 0.4 ** 2, rel=0.12)
    else:
        assert moved < 1e-3


def test_arm_does_not_drift_without_commands(world):
    q = world.d.qpos[world.q_adr].copy()
    run(world, 3.0)
    assert np.abs(world.d.qpos[world.q_adr] - q).max() < 1e-4


@pytest.mark.parametrize("seed", range(3))
def test_controller_reaches_joint_targets(world, seed):
    rng = np.random.default_rng(seed)
    c = Controller(world)
    c.q_des = c.q_des + rng.uniform(-0.25, 0.25, 7)
    c.q_des = np.clip(c.q_des, world.arm_range[:, 0] + 0.05, world.arm_range[:, 1] - 0.05)
    target = c.q_des.copy()
    run(world, 3.0, c)
    assert np.abs(world.d.qpos[world.q_adr] - target).max() < 2e-3
    assert np.abs(world.d.qvel[world.v_adr]).max() < 0.02


def test_gripper_follows_width_commands(world):
    c = Controller(world)
    for width in (0.0, 0.08, 0.035):
        c.command_gripper(width, 20.0, speed=0.1)
        run(world, 1.5, c)
        assert world.width() == pytest.approx(width, abs=6e-4)


def test_grip_holds_about_coulomb_force(world):
    """20 N per finger, friction 1: the peg should leave the grip near 2 x 1 x 20 = 40 N."""
    w, c = world, Controller(world)
    mujoco.mj_forward(w.m, w.d)
    hand_R = w.d.xmat[w.hand].reshape(3, 3).copy()
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, hand_R.reshape(9))
    place_peg(w, w.d.site_xpos[w.grasp_site], quat)
    w.m.body_gravcomp[w.peg] = 1.0
    try:
        c.command_gripper(0.0, 20.0, speed=0.1)
        run(w, 1.5, c)
        relative = lambda: w.d.xmat[w.hand].reshape(3, 3).T @ (w.d.xpos[w.peg] - w.d.xpos[w.hand])
        held = relative().copy()
        pull_out = None
        for force in np.arange(10.0, 80.0, 2.0):
            w.d.xfrc_applied[w.peg, :3] = force * hand_R[:, 2]
            run(w, 0.25, c)
            if np.linalg.norm(relative() - held) > 0.005:
                pull_out = force
                break
        assert pull_out is not None and 30.0 <= pull_out <= 52.0, pull_out
    finally:
        w.m.body_gravcomp[w.peg] = 0.0


@pytest.mark.parametrize("offset_mm, enters", [(0.0, True), (0.5, True), (1.0, True), (4.5, False)])
def test_hole_accepts_only_aligned_pegs(world, offset_mm, enters):
    """0.5 mm clearance, 2 mm hole chamfer, 1.5 mm peg chamfer (red peg, plate): a FREE-dropped peg goes in up to 1 mm off the axis
    and stays out at 4.5 mm. In between (1.5-3 mm) it tilts and wedges 6-12 mm deep, as a tight fit does when dropped off-axis;
    the demonstrator holds the peg and servos it onto the axis before inserting."""
    name = world.cfg["parts"]["nominal_target"]
    layout = place_parts(world.cfg, 0)
    world.reset(layout)
    p = peg_cfg(world.cfg, name)
    hole_xy, top = hole_world(world.cfg, layout, name)
    place_peg(world, (hole_xy[0] + offset_mm / 1000, hole_xy[1], top + p["length"] / 2 + 0.001))
    run(world, 1.0)
    bottom = world.d.xpos[world.peg][2] - world.d.xmat[world.peg].reshape(3, 3)[2, 2] * p["length"] / 2
    depth = top - bottom
    # a misaligned peg may tip a few millimetres into the mouth, but it must not go in
    assert (depth > 0.016) if enters else (depth < 0.006), f"depth {depth * 1000:.1f} mm"


def test_stays_finite_under_random_commands(world):
    rng = np.random.default_rng(7)
    c = Controller(world)
    for _ in range(25):
        c.q_des = np.clip(c.q_des + rng.uniform(-0.2, 0.2, 7), world.arm_range[:, 0] + 0.1, world.arm_range[:, 1] - 0.1)
        c.command_gripper(rng.uniform(0, 0.08), 30.0, speed=0.2)
        run(world, 0.2, c)
        assert np.isfinite(world.d.qpos).all() and np.abs(world.d.qvel[world.v_adr]).max() < 6.0
    assert world.d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number == 0
