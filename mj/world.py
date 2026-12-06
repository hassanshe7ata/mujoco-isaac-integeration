"""MuJoCo world = the ASU-FR3 model v9f (identified FR3 arm + fin-ray gripper) + the lab's table area, parts, D405 view.

MuJoCo is the only physics engine. Nothing here depends on Isaac Sim.
"""
import re
import sys
from pathlib import Path

import mujoco
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from lab_geometry import COLOURS, load_lab_config, table_area            # noqa: E402
from parts import part_pose, place_parts                                  # noqa: E402

ARM = [f"fr3_joint{i}" for i in range(1, 8)]
FINGERS = ["fr3_finger_joint1", "fr3_finger_joint2"]


def load_config():
    return yaml.safe_load((ROOT / "config" / "scene.yaml").read_text())


def mat2quat(R):
    q = np.zeros(4)
    mujoco.mju_mat2Quat(q, np.asarray(R, float).reshape(9))
    return q                                   # w x y z


def quat_xyzw_to_mat(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def camera_pose(cfg):
    """D405 in the hand as a MuJoCo/USD camera (looks along -z, +y up)."""
    c = cfg["camera"]
    R = quat_xyzw_to_mat(c["optical_quat_xyzw"]) @ np.diag([1.0, -1.0, -1.0])   # from ROS optical
    return np.array(c["optical_xyz"], float), R


def block_wedges(cfg):
    """Convex pieces of a square block with a round, chamfered through hole (block frame, bottom at z=0)."""
    b = cfg["block"]
    half, height = b["size"][0] / 2, b["size"][2]
    n, ch = b["segments"], b["chamfer"]
    assert n % 8 == 0 and abs(b["size"][0] - b["size"][1]) < 1e-9
    inner = b["hole_radius"] / np.cos(np.pi / n)          # the polygon's flats sit exactly on the hole radius
    pieces = []
    for i in range(n):
        points = []
        for a in (2 * np.pi * i / n, 2 * np.pi * (i + 1) / n):
            u = np.array([np.cos(a), np.sin(a)])
            outer = u * half / np.abs(u).max()
            for r_xy, z in ((u * inner, 0.0), (u * inner, height - ch), (u * (inner + ch / np.cos(np.pi / n)), height),
                            (outer, 0.0), (outer, height)):
                points.append((r_xy[0], r_xy[1], z))
        pieces.append(np.array(points))
    return pieces


def _fmt(v):
    return " ".join(f"{x:.9g}" for x in np.ravel(v))


def _static_xml(cfg):
    """The table area as fixed world geoms, in the MuJoCo frame (arm table top at z = 0)."""
    lab = load_lab_config()
    mu, out = cfg["static"]["table_friction"], []
    for s in table_area(lab):
        pos = s["center"] - [0, 0, lab["table"]["height"]]
        a = np.radians(s["yaw_deg"]) / 2
        quat = [np.cos(a), 0, 0, np.sin(a)]
        if s["kind"] == "cylinder" and s["axis"] != "Z":
            c = np.sqrt(0.5)
            quat = [c, 0, c, 0] if s["axis"] == "X" else [c, -c, 0, 0]
        out.append(f'<geom name="lab_{s["name"].replace("/", "_")}" type="{s["kind"]}" pos="{_fmt(pos)}" quat="{_fmt(quat)}" '
                   f'size="{_fmt(s["half"])}" friction="{mu} 0.005 0.0001" rgba="{_fmt([*COLOURS[s["material"]], 1])}" group="0"/>')
    return out


def _peg_body(cfg, name, pose, rgba, barrel):
    """A free peg-shaped part. MuJoCo gives a cylinder on a box a single contact point, so it would wobble: small
    spheres flush with the surface carry it instead (the end face always, the side too for parts that may lie)."""
    p = cfg["peg"]
    contact = (f'condim="{6 if barrel else 4}" friction="{p["friction"]} 0.02 {0.001 if barrel else 0.0001}" '
               'solref="0.004 1" solimp="0.95 0.99 0.001"')
    half, lift, foot, shrink = p["length"] / 2, 5e-5, 0.001, 1e-4 if barrel else 0.0
    spot = [((p["radius"] - foot - 1e-4) * np.cos(a), (p["radius"] - foot - 1e-4) * np.sin(a), foot - half)
            for a in np.arange(8) * np.pi / 4]
    if barrel:
        spot += [((p["radius"] - foot) * np.cos(a), (p["radius"] - foot) * np.sin(a), z)
                 for z in (-(half - 0.003), half - 0.003) for a in np.arange(16) * np.pi / 8]
    feet = "".join(f'<geom name="{name}_foot{i}" type="sphere" size="{foot}" mass="0" {contact} rgba="{_fmt(rgba)}" '
                   f'pos="{_fmt(at)}"/>' for i, at in enumerate(spot))
    return (f'<body name="{name}" pos="{_fmt(pose[:3])}" quat="{_fmt(pose[3:])}"><freejoint name="{name}_free"/>'
            f'<geom name="{name}" type="cylinder" size="{p["radius"] - shrink} {half - lift / 2}" pos="0 0 {lift / 2}" '
            f'mass="{p["mass"]}" {contact} rgba="{_fmt(rgba)}"/>{feet}</body>')


def free_parts(cfg, layout):
    """(name, qpos, rgba, may lie on its side) of every loose part, in the order they are added to the model."""
    out = [("peg", part_pose(cfg, layout["peg"]["xy"]), cfg["peg"]["rgba"], False)]
    for given, s in zip(cfg["parts"]["spares"], layout["spares"]):
        out.append((s["name"], part_pose(cfg, s["xy"], s["yaw_deg"], s["lying"]), given["rgba"], True))
    return out


def block_quat(layout):
    a = np.radians(layout["block"]["yaw_deg"]) / 2
    return [np.cos(a), 0.0, 0.0, np.sin(a)]


def _task_xml(cfg, layout, objects):
    """Assets and world bodies added to the ASU model: the table area and (optionally) the block and loose parts."""
    b = cfg["block"]
    assets, world = [], _static_xml(cfg)
    if objects:
        geoms = []
        for i, pts in enumerate(block_wedges(cfg)):
            assets.append(f'<mesh name="block_{i:02d}" vertex="{_fmt(pts)}"/>')
            geoms.append(f'<geom name="block_{i:02d}" type="mesh" mesh="block_{i:02d}" condim="4" '
                         f'friction="{b["friction"]} 0.005 0.0001" solref="0.004 1" rgba="{_fmt(b["rgba"])}"/>')
        world.append(f'<body name="block" pos="{_fmt([*layout["block"]["xy"], 0.0])}" quat="{_fmt(block_quat(layout))}">'
                     + "".join(geoms) + "</body>")
        world.extend(_peg_body(cfg, *part) for part in free_parts(cfg, layout))
    return "\n".join(assets), "\n".join(world)


def augment_model(cfg, layout=None, objects=True):
    """The ASU robot model, unchanged, plus the task bodies, the D405 view and a keyframe that includes the parts.

    Task bodies come after the robot in the world body, so the robot's joint addresses stay where they were.
    """
    xml = (ROOT / cfg["physics"]["model"]).read_text()
    layout = layout or place_parts(cfg)
    assets, world = _task_xml(cfg, layout, objects)
    cam_pos, cam_R = camera_pose(cfg)
    c = cfg["camera"]
    fovy = np.degrees(2 * np.arctan(c["height"] / 2 / c["fy"]))
    camera = f'<camera name="d405" pos="{_fmt(cam_pos)}" quat="{_fmt(mat2quat(cam_R))}" fovy="{fovy:.6f}"/>'
    start = xml.index('<body name="hand" gravcomp="1"')
    insert = xml.index(">", start) + 1
    xml = xml[:insert] + "\n" + camera + xml[insert:]
    xml = xml.replace("</asset>", assets + "\n</asset>", 1)
    end = xml.rindex("</worldbody>")
    xml = xml[:end] + world + "\n" + xml[end:]
    if objects:
        def extend(match):
            return f'{match.group(1)} {_fmt([v for part in free_parts(cfg, layout) for v in part[1]])}"'

        xml, n = re.subn(r'(<key name="home" qpos="[^"]*)"', extend, xml, count=1)
        if n != 1:
            raise RuntimeError("no 'home' keyframe in the ASU model: it changed, update mj/world.py")
    return xml


def build_xml(cfg, objects=True, layout=None):
    """A self-contained world for the offline tests and the renderer (same bodies as the stack's scene)."""
    model_path = ROOT / cfg["physics"]["model"]
    xml = augment_model(cfg, layout, objects)
    xml = xml.replace('meshdir="assets"', f'meshdir="{model_path.parent / "assets"}"')
    return xml.replace("</mujoco>", f'<option timestep="{cfg["physics"]["timestep"]}" gravity="0 0 -9.81"/>\n'
                                    '<visual><global offwidth="848" offheight="480"/><map znear="0.005"/></visual>\n</mujoco>')


class World:
    """Compiled model plus the indices the controller, logger and tests need."""

    def __init__(self, cfg=None, objects=True, xml=None):
        self.cfg = cfg or load_config()
        self.m = mujoco.MjModel.from_xml_string(xml or build_xml(self.cfg, objects))
        self.d = mujoco.MjData(self.m)
        self.objects = objects
        m = self.m

        def ident(kind, name):
            i = mujoco.mj_name2id(m, kind, name)
            if i < 0:
                raise KeyError(name)
            return i

        J, A, B = mujoco.mjtObj.mjOBJ_JOINT, mujoco.mjtObj.mjOBJ_ACTUATOR, mujoco.mjtObj.mjOBJ_BODY
        self.ident = ident
        self.q_adr = np.array([m.jnt_qposadr[ident(J, n)] for n in ARM])
        self.v_adr = np.array([m.jnt_dofadr[ident(J, n)] for n in ARM])
        self.f_adr = np.array([m.jnt_qposadr[ident(J, n)] for n in FINGERS])
        self.fv_adr = np.array([m.jnt_dofadr[ident(J, n)] for n in FINGERS])
        self.arm_range = np.array([m.jnt_range[ident(J, n)] for n in ARM])
        self.arm_act = np.array([ident(A, n + "_motor") for n in ARM])
        self.hand_act = ident(A, "fr3_hand_motor")
        self.hand = ident(B, "hand")
        self.grasp_site = ident(mujoco.mjtObj.mjOBJ_SITE, "hand_tcp")      # the ASU model's TCP
        if objects:
            self.peg = ident(B, "peg")
            self.block = ident(B, "block")
            self.parts = ["peg"] + [s["name"] for s in self.cfg["parts"]["spares"]]      # the loose ones
            self.part_q = {n: m.jnt_qposadr[ident(J, n + "_free")] for n in self.parts}
            self.peg_q = self.part_q["peg"]
        n = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_NUMERIC, "command_delay_steps")
        self.delay_steps = int(m.numeric_data[m.numeric_adr[n]]) if n >= 0 else 0
        self.reset()

    def place_block(self, layout):
        self.m.body_pos[self.block][:2] = layout["block"]["xy"]
        self.m.body_quat[self.block] = block_quat(layout)

    def reset(self, layout=None, width=0.08):
        m, d = self.m, self.d
        layout = layout or place_parts(self.cfg)
        if self.objects:
            self.place_block(layout)
        mujoco.mj_resetData(m, d)
        d.qpos[self.q_adr] = self.cfg["harness"]["home"]
        d.qpos[self.f_adr] = width / 2
        if self.objects:
            for name, pose, _, _ in free_parts(self.cfg, layout):
                d.qpos[self.part_q[name]:self.part_q[name] + 7] = pose
        mujoco.mj_forward(m, d)

    def width(self):
        return float(self.d.qpos[self.f_adr].sum())

    def contacts_on(self, body):
        """Total contact force magnitude on a body (N)."""
        total, f = 0.0, np.zeros(6)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if body in (self.m.geom_bodyid[c.geom1], self.m.geom_bodyid[c.geom2]):
                mujoco.mj_contactForce(self.m, self.d, i, f)
                total += float(np.linalg.norm(f[:3]))
        return total
