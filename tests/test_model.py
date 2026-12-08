"""Is the MuJoCo model the robot we think it is? Checked against the URDF the CRISP controllers use (exported by
./run.sh setup), the identified arm model (v8f), the original v9f file and the lab's camera reference."""
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
import pytest

from conftest import ROOT
from export_model import export_model
from lab_geometry import compute_layout, load_lab_config, table_area
from parts import hole_radius, hole_world, peg_cfg, place_parts
from world import ARM, FINGERS, World, camera_pose

URDF = ET.parse(ROOT / "build" / "stack" / "data" / "urdf" / "fr3.urdf").getroot()          # ASU's, v9f hand
CAMERA_URDF = ET.parse(ROOT / "assets" / "robot" / "fr3_custom_gripper.urdf").getroot()   # lab's camera reference


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def urdf_poses(q, urdf=URDF):
    """Forward kinematics straight from the URDF text: link name -> 4x4 pose in the base."""
    children = {j.find("child").get("link") for j in urdf.findall("joint")}
    poses = {j.find("parent").get("link"): np.eye(4) for j in urdf.findall("joint") if j.find("parent").get("link") not in children}
    pending = list(urdf.findall("joint"))
    while pending:
        before = len(pending)
        for joint in list(pending):
            parent = joint.find("parent").get("link")
            if parent not in poses:
                continue
            origin = joint.find("origin")
            T = np.eye(4)
            if origin is not None:
                T[:3, :3] = rpy_matrix(*map(float, origin.get("rpy", "0 0 0").split()))
                T[:3, 3] = list(map(float, origin.get("xyz", "0 0 0").split()))
            value = q.get(joint.get("name"), 0.0)
            if joint.get("type") in ("revolute", "prismatic"):
                axis = np.array(list(map(float, joint.find("axis").get("xyz").split())))
                M = np.eye(4)
                if joint.get("type") == "prismatic":
                    M[:3, 3] = axis * value
                else:
                    K = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
                    M[:3, :3] = np.eye(3) + np.sin(value) * K + (1 - np.cos(value)) * K @ K
                T = T @ M
            poses[joint.find("child").get("link")] = poses[parent] @ T
            pending.remove(joint)
        assert len(pending) < before, "URDF tree is not connected"
    return poses


def body_pose(w, name):
    b = w.ident(mujoco.mjtObj.mjOBJ_BODY, name)
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = w.d.xmat[b].reshape(3, 3), w.d.xpos[b]
    return T


@pytest.mark.parametrize("seed", range(25))
def test_kinematics_match_the_controllers_urdf(world, seed):
    rng = np.random.default_rng(seed)
    q = rng.uniform(world.arm_range[:, 0], world.arm_range[:, 1])
    f = rng.uniform(0.0, 0.04)
    world.d.qpos[world.q_adr], world.d.qpos[world.f_adr] = q, f
    mujoco.mj_kinematics(world.m, world.d)
    urdf = urdf_poses({**dict(zip(ARM, q)), "fr3_finger_joint1": f, "fr3_finger_joint2": f})
    pairs = [(f"fr3_link{i}", f"fr3_link{i}") for i in range(1, 8)]
    pairs += [("hand", "fr3_hand"), ("leftfinger", "fr3_leftfinger"), ("rightfinger", "fr3_rightfinger")]
    for mj_name, urdf_name in pairs:
        np.testing.assert_allclose(body_pose(world, mj_name), urdf[urdf_name], atol=2e-5, err_msg=mj_name)
    np.testing.assert_allclose(world.d.site_xpos[world.grasp_site], urdf["fr3_hand_tcp"][:3, 3], atol=2e-5)


def test_camera_is_the_lab_reference_view(cfg):
    pos, R = camera_pose(cfg)
    urdf = urdf_poses({}, CAMERA_URDF)
    frame = np.linalg.inv(urdf["fr3_hand"]) @ urdf["d405_optical_frame"]
    usd_camera_in_frame = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])      # D405 is mounted landscape
    np.testing.assert_allclose(pos, frame[:3, 3], atol=1e-4)
    np.testing.assert_allclose(R, frame[:3, :3] @ usd_camera_in_frame, atol=2e-4)


def test_task_additions_leave_the_asu_robot_unchanged(world, cfg):
    path = ROOT / cfg["physics"]["model"]
    original = mujoco.MjModel.from_xml_string(path.read_text().replace('meshdir="assets"', f'meshdir="{path.parent / "assets"}"'))
    for b in range(1, original.nbody):
        name = mujoco.mj_id2name(original, mujoco.mjtObj.mjOBJ_BODY, b)
        k = world.ident(mujoco.mjtObj.mjOBJ_BODY, name)
        for field in ("body_mass", "body_inertia", "body_pos", "body_quat", "body_gravcomp"):
            np.testing.assert_array_equal(getattr(world.m, field)[k], getattr(original, field)[b], err_msg=f"{name} {field}")
    for j in range(original.njnt):
        name = mujoco.mj_id2name(original, mujoco.mjtObj.mjOBJ_JOINT, j)
        k = world.ident(mujoco.mjtObj.mjOBJ_JOINT, name)
        for field in ("dof_armature", "dof_damping", "dof_frictionloss", "dof_solref", "dof_solimp"):
            np.testing.assert_array_equal(getattr(world.m, field)[world.m.jnt_dofadr[k]],
                                          getattr(original, field)[original.jnt_dofadr[j]], err_msg=f"{name} {field}")
    for g in range(original.ngeom):
        name = mujoco.mj_id2name(original, mujoco.mjtObj.mjOBJ_GEOM, g)
        if name:
            k = world.ident(mujoco.mjtObj.mjOBJ_GEOM, name)
            for field in ("geom_pos", "geom_size", "geom_friction", "geom_solref"):
                np.testing.assert_array_equal(getattr(world.m, field)[k], getattr(original, field)[g], err_msg=f"{name} {field}")
    assert world.m.opt.impratio == original.opt.impratio and world.m.opt.cone == original.opt.cone


def test_arm_is_the_identified_v8f_arm(world):
    path = ROOT / "build" / "asu" / "models" / "fr3_fric_gravcomp_v8f.xml"
    reference = mujoco.MjModel.from_xml_string(path.read_text().replace('meshdir="assets"', f'meshdir="{path.parent / "assets"}"'))
    for name in ARM:
        j = world.ident(mujoco.mjtObj.mjOBJ_JOINT, name)
        k = mujoco.mj_name2id(reference, mujoco.mjtObj.mjOBJ_JOINT, name)
        for field in ("dof_armature", "dof_damping", "dof_frictionloss", "dof_solref", "dof_solimp"):
            np.testing.assert_array_equal(getattr(world.m, field)[world.m.jnt_dofadr[j]],
                                          getattr(reference, field)[reference.jnt_dofadr[k]], err_msg=f"{name} {field}")
        np.testing.assert_array_equal(world.m.jnt_range[j], reference.jnt_range[k])
    for i in range(1, 8):
        b = world.ident(mujoco.mjtObj.mjOBJ_BODY, f"fr3_link{i}")
        c = mujoco.mj_name2id(reference, mujoco.mjtObj.mjOBJ_BODY, f"fr3_link{i}")
        assert world.m.body_mass[b] == reference.body_mass[c]
        np.testing.assert_array_equal(world.m.body_inertia[b], reference.body_inertia[c])
    assert world.delay_steps == 2


def test_joint_limits_inside_urdf(world):
    limits = {j.get("name"): j.find("limit") for j in URDF.findall("joint") if j.find("limit") is not None}
    for name, (lo, hi) in zip(ARM, world.arm_range):
        assert lo >= float(limits[name].get("lower")) - 1e-6 and hi <= float(limits[name].get("upper")) + 1e-6
    for name in FINGERS:
        lo, hi = world.m.jnt_range[world.ident(mujoco.mjtObj.mjOBJ_JOINT, name)]
        assert lo >= float(limits[name].get("lower")) - 1e-6 and hi <= float(limits[name].get("upper")) + 1e-6


def test_masses_and_inertias_are_physical(world):
    m = world.m
    for b in range(1, m.nbody):
        if m.body_mass[b] == 0:
            continue
        i = np.sort(m.body_inertia[b])
        assert i[0] > 0 and i[0] + i[1] >= i[2] * (1 - 1e-6), mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, b)
    assert m.body_subtreemass[world.hand] == pytest.approx(0.756620 + 2 * 0.01007, abs=1e-5)      # ASU v9f values
    for name in world.parts:
        assert m.body_mass[world.ident(mujoco.mjtObj.mjOBJ_BODY, name)] == pytest.approx(peg_cfg(world.cfg, name)["mass"])


def test_scene_starts_without_penetration(world):
    for width in (0.08, world.cfg["task"]["open_width"]):
        world.reset(width=width)
        deepest = min([world.d.contact[i].dist for i in range(world.d.ncon)] + [0.0])
        assert deepest > -5e-4, f"penetration {deepest * 1000:.2f} mm at width {width}"


def test_holes_have_the_configured_radius(world):
    """Every blind hole of the plate: the simulated radius (CAD radius widened to the minimum clearance), all the way round."""
    cfg = world.cfg
    layout = place_parts(cfg, 0)
    world.reset(layout)
    n = cfg["plate"]["segments"]
    group = np.array([0, 0, 0, 1, 0, 0], np.uint8)                 # the plate's collision pieces are group 3
    geom = np.zeros(1, np.int32)
    for name in world.parts:
        hole_xy, top = hole_world(cfg, layout, name)
        r = hole_radius(cfg, name)
        assert r - peg_cfg(cfg, name)["radius"] >= cfg["plate"]["min_clearance"] - 1e-9
        centre = np.array([*hole_xy, (cfg["plate"]["floor"] + top - cfg["plate"]["chamfer"]) / 2])
        for angle in np.linspace(0, 2 * np.pi, 97)[:-1] + 0.013:  # not along the seams between wedges
            direction = np.array([np.cos(angle), np.sin(angle), 0.0])
            distance = mujoco.mj_ray(world.m, world.d, centre, direction, group, 1, -1, geom)
            assert r - 1e-5 <= distance <= r / np.cos(np.pi / n) + 1e-5, (name, angle, distance)
        down = mujoco.mj_ray(world.m, world.d, centre, np.array([0, 0, -1.0]), group, 1, -1, geom)
        assert down == pytest.approx(centre[2] - cfg["plate"]["floor"], abs=1e-5), name      # blind: the floor is there


def test_exported_visuals_cover_every_moving_body(world, tmp_path):
    import json

    count = export_model(world, tmp_path / "model.npz")
    data = np.load(tmp_path / "model.npz")
    info = json.loads(str(data["info"]))
    drawn = {g["body"] for g in info["geoms"]}
    expected = {f"fr3_link{i}" for i in range(8)} | {"hand", "leftfinger", "rightfinger", "plate", *world.parts}
    assert expected <= drawn and count == len(info["geoms"])
    assert all(f"{g['mesh']}_v" in data for g in info["geoms"] if g["kind"] == "mesh")


def test_side_table_is_where_and_what_the_lab_says(world):
    """62 x 62 cm, top level with the arm table, touching it, centred on the arm base."""
    boxes = {}
    for g in range(world.m.ngeom):
        name = mujoco.mj_id2name(world.m, mujoco.mjtObj.mjOBJ_GEOM, g) or ""
        if name.startswith("lab_SideTable_"):
            boxes[name[14:]] = (world.m.geom_pos[g] - world.m.geom_size[g], world.m.geom_pos[g] + world.m.geom_size[g])
    lo = np.min([v[0] for v in boxes.values()], axis=0)
    hi = np.max([v[1] for v in boxes.values()], axis=0)
    arm_table_edge = compute_layout(load_lab_config())["table_x_max"]
    assert hi[2] == pytest.approx(0.0, abs=1e-6) and lo[2] == pytest.approx(-0.90, abs=1e-6)
    assert lo[0] == pytest.approx(arm_table_edge, abs=2e-4)
    np.testing.assert_allclose(hi[:2] - lo[:2], 0.62, atol=1e-6)
    assert (lo[1] + hi[1]) / 2 == pytest.approx(0.0, abs=1e-6)
    np.testing.assert_allclose((boxes["top"][1] - boxes["top"][0])[:2], 0.60, atol=1e-6)
    np.testing.assert_allclose((boxes["leg_00"][1] - boxes["leg_00"][0])[:2], 0.045, atol=1e-6)


def test_arm_table_area_matches_the_lab(world):
    """160 x 100 cm table top at z = 0, 25 cm and 13 cm from the base, floor 90 cm below; every lab shape is in MuJoCo."""
    def box(name):
        g = world.ident(mujoco.mjtObj.mjOBJ_GEOM, "lab_" + name)
        return world.m.geom_pos[g] - world.m.geom_size[g], world.m.geom_pos[g] + world.m.geom_size[g]

    rims = [box(f"Table_rim_{s}") for s in ("front", "back", "left", "right")]
    lo, hi = np.min([r[0] for r in rims], axis=0), np.max([r[1] for r in rims], axis=0)
    np.testing.assert_allclose(hi[:2] - lo[:2], (1.00, 1.60), atol=1e-6)
    assert hi[2] == pytest.approx(0.0, abs=1e-6)
    lab = load_lab_config()
    assert hi[1] == pytest.approx(lab["robot"]["clearance_right"] + lab["robot"]["base_half_width"], abs=1e-6)
    assert box("Floor_slab")[1][2] == pytest.approx(-0.90, abs=1e-6)
    names = {mujoco.mj_id2name(world.m, mujoco.mjtObj.mjOBJ_GEOM, g) for g in range(world.m.ngeom)}
    assert {"lab_" + s["name"].replace("/", "_") for s in table_area()} <= names
    for part in ("TableProps_Monitor_panel", "TableProps_EStop_button", "Table_shelf_board", "Table_leg_00", "ShelfProps_PCTower_case"):
        assert "lab_" + part in names


def test_environment_camera_frames_the_work_table(cfg):
    """Every layout's parts and hole, and the hand's working height over them, are in the environment image, and
    little of the image is the room beyond the two tables."""
    c, lab = cfg["environment_camera"], load_lab_config()
    eye, target = np.array(c["eye"]), np.array(c["target"])
    back = (eye - target) / np.linalg.norm(eye - target)
    right = np.cross((0, 0, 1.0), back) / np.linalg.norm(np.cross((0, 0, 1.0), back))
    up = np.cross(back, right)
    w, h, f = c["width"], c["height"], c["fx"]

    def inside(p):
        q = np.array(p) - eye
        depth = -q @ back
        x, y = w / 2 + f * (q @ right) / depth, h / 2 - f * (q @ up) / depth
        return depth > 0 and 6 <= x < w - 6 and 6 <= y < h - 6

    for seed in range(300):
        layout = place_parts(cfg, seed)
        target = layout["pegs"][layout["target"]]["xy"]
        points = [[*layout["plate"]["xy"], 0.02]] + [[*p["xy"], 0.04] for p in layout["pegs"].values()]
        points += [[*target, 0.17], [*layout["plate"]["xy"], 0.17]]                     # the grasp point while working
        assert all(inside(p) for p in points), seed
    u, v = np.meshgrid(np.arange(4, w, 8), np.arange(4, h, 8))
    rays = np.outer((u.ravel() - w / 2) / f, right) - np.outer((v.ravel() - h / 2) / f, up) - back
    with np.errstate(divide="ignore"):
        t = np.where(rays[:, 2] < 0, -eye[2] / rays[:, 2], np.inf)
    hit = eye + rays * np.where(np.isfinite(t), t, 1e6)[:, None]                          # on the table-top plane
    edge = compute_layout(lab)["table_x_max"]
    side = (hit[:, 0] >= edge) & (hit[:, 0] <= edge + lab["side_table"]["size"]) & (np.abs(hit[:, 1]) <= lab["side_table"]["size"] / 2)
    arm = (hit[:, 0] >= edge - lab["table"]["width"]) & (hit[:, 0] < edge) & (hit[:, 1] >= -1.2556) & (hit[:, 1] <= 0.3444)
    assert side.mean() > 0.55 and 1 - side.mean() - arm.mean() < 0.20, (side.mean(), arm.mean())


def test_parts_are_placed_on_the_side_table(cfg):
    area, gap = cfg["parts"]["area"], cfg["parts"]["min_gap"]
    yaws, targets = [], set()
    for seed in range(200):
        layout = place_parts(cfg, seed)
        items = [layout["plate"], *layout["pegs"].values()]
        xy = np.array([i["xy"] for i in items])
        assert (xy[:, 0] >= area["x"][0]).all() and (xy[:, 0] <= area["x"][1]).all()
        assert (xy[:, 1] >= area["y"][0]).all() and (xy[:, 1] <= area["y"][1]).all()
        assert min(np.linalg.norm(xy[i] - xy[j]) for i in range(len(xy)) for j in range(i)) >= gap - 1e-4, seed
        assert layout == place_parts(cfg, seed)
        yaws.append(layout["plate"]["yaw_deg"])
        targets.add(layout["target"])
    assert min(yaws) < -150 and max(yaws) > 150
    assert targets == {p["name"] for p in cfg["pegs"]}                                 # every peg is the target in some seed


@pytest.mark.parametrize("seed", range(8))
def test_parts_rest_where_they_are_put(seed):
    """Every peg stays put on the side table, without sinking, sliding or toppling."""
    w = World()
    w.reset(place_parts(w.cfg, seed), width=0.06)
    start = {n: w.d.qpos[a:a + 7].copy() for n, a in w.part_q.items()}
    for _ in range(3000):
        w.d.ctrl[w.arm_act] = 0.0
        mujoco.mj_step(w.m, w.d)
    for name, a in w.part_q.items():
        assert np.linalg.norm(w.d.qpos[a:a + 3] - start[name][:3]) < 1e-3, name
        assert abs(np.dot(w.d.qpos[a + 3:a + 7], start[name][3:])) > 0.9999, name
