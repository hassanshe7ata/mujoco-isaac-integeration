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
from parts import hole_radius, part_pose, peg_cfg, place_parts, plate_quat   # noqa: E402

PARTS_DIR = "@PARTS_DIR@/"      # STL folder in mesh file names: stage.py / build_xml put the real path in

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


def _clip(poly, n, c):
    """Convex polygon (k, 2) clipped to the half-plane n . x <= c."""
    out = []
    for i in range(len(poly)):
        p, q = poly[i], poly[(i + 1) % len(poly)]
        dp, dq = n @ p - c, n @ q - c
        if dp <= 0:
            out.append(p)
        if dp * dq < 0:
            out.append(p + (q - p) * dp / (dp - dq))
    return np.array(out)


def plate_pieces(cfg):
    """Convex pieces of the plate (plate frame: centre of the bottom face at the origin): a floor slab, and around each blind
    hole a ring of wedges that fills the hole's cell of the plate (the plate split between the holes by their bisectors).
    Each wedge: the hole's polygon flat (on the hole radius), the 45 deg chamfer at the top, and the cell's outline in its sector."""
    pl = cfg["plate"]
    sx, sy, h = pl["size"]
    fl, ch, n = pl["floor"], pl["chamfer"], pl["segments"]
    assert n % 8 == 0
    rect = np.array([[-sx / 2, -sy / 2], [sx / 2, -sy / 2], [sx / 2, sy / 2], [-sx / 2, sy / 2]])
    centres = {k: np.array(v["xy"]) - np.array([sx, sy]) / 2 for k, v in pl["holes"].items()}
    pieces = [np.array([[x, y, z] for x, y in rect for z in (0.0, fl)])]
    for name, c in centres.items():
        cell = rect.copy()
        for other, o in centres.items():                    # Voronoi cell: closer to this hole than to any other
            if other != name:
                d = o - c
                cell = _clip(cell, d, d @ (c + o) / 2)
        r = hole_radius(cfg, name) / np.cos(np.pi / n)    # polygon flats sit exactly on the hole radius
        for i in range(n):
            a0, a1 = 2 * np.pi * i / n, 2 * np.pi * (i + 1) / n
            u0, u1 = np.array([np.cos(a0), np.sin(a0)]), np.array([np.cos(a1), np.sin(a1)])
            sector = _clip(_clip(cell, np.array([u0[1], -u0[0]]), np.array([u0[1], -u0[0]]) @ c),
                           np.array([-u1[1], u1[0]]), np.array([-u1[1], u1[0]]) @ c)
            pts = [(*(c + u * r), z) for u in (u0, u1) for z in (fl, h - ch)]
            pts += [(*(c + u * (r + ch / np.cos(np.pi / n))), h) for u in (u0, u1)]
            sector = [xy for xy in sector if np.linalg.norm(xy - c) > r]     # drop the sector's apex (the hole centre)
            pts += [(*xy, z) for xy in sector for z in (fl, h)]
            pieces.append(np.array(pts))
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


def peg_chamfer_points(cfg, name, n=32):
    """The peg's chamfered bottom (a convex frustum, body frame at the peg's centre): radius - chamfer at the bottom face, full radius above."""
    p, ch = peg_cfg(cfg, name), cfg["peg_bottom_chamfer"]
    half = p["length"] / 2
    a = np.arange(n) * 2 * np.pi / n
    rim = lambda r, z: [(r * np.cos(t), r * np.sin(t), z) for t in a]
    return np.array(rim(p["radius"] - ch, -half) + rim(p["radius"], -half + ch))


def _peg_body(cfg, name, pose):
    """A free standing peg: for collision a cylinder above the 45 deg bottom chamfer plus that chamfer as a convex frustum (it guides the
    peg into the hole, as on the CAD part); small spheres flush with the bottom face carry it (MuJoCo gives a cylinder on a box a single
    contact point). Its CAD STL is drawn (contype 0, group 2)."""
    p = peg_cfg(cfg, name)
    rgba, mu, ch = p["rgba"], cfg["peg_friction"], cfg["peg_bottom_chamfer"]
    contact = f'condim="4" friction="{mu} 0.02 0.0001" solref="0.004 1" solimp="0.95 0.99 0.001"'
    half, foot = p["length"] / 2, 0.001
    body_half = (p["length"] - ch) / 2                                  # the cylinder part, above the chamfer
    spot = [((p["radius"] - ch - foot - 1e-4) * np.cos(a), (p["radius"] - ch - foot - 1e-4) * np.sin(a), foot - half)
            for a in np.arange(8) * np.pi / 4]
    feet = "".join(f'<geom name="{name}_foot{i}" type="sphere" size="{foot}" mass="0" {contact} group="3" rgba="{_fmt(rgba)}" '
                   f'pos="{_fmt(at)}"/>' for i, at in enumerate(spot))
    return (f'<body name="{name}" pos="{_fmt(pose[:3])}" quat="{_fmt(pose[3:])}"><freejoint name="{name}_free"/>'
            f'<geom name="{name}" type="cylinder" size="{p["radius"]} {body_half}" pos="0 0 {ch / 2}" '
            f'mass="{p["mass"]}" {contact} group="3" rgba="{_fmt(rgba)}"/>'
            f'<geom name="{name}_chamfer" type="mesh" mesh="{name}_chamfer" mass="0" {contact} group="3" rgba="{_fmt(rgba)}"/>{feet}'
            f'<geom name="{name}_visual" type="mesh" mesh="{name}_stl" pos="0 0 {-half}" contype="0" conaffinity="0" mass="0" group="2" '
            f'rgba="{_fmt(rgba)}"/></body>')


def free_parts(cfg, layout):
    """(name, qpos) of every loose part, in the order they are added to the model."""
    return [(p["name"], part_pose(cfg, p["name"], layout["pegs"][p["name"]]["xy"], layout["pegs"][p["name"]]["yaw_deg"]))
            for p in cfg["pegs"]]


def _task_xml(cfg, layout, objects):
    """Assets and world bodies added to the ASU model: the table area and (optionally) the plate and the pegs."""
    pl = cfg["plate"]
    assets, world = [], _static_xml(cfg)
    if objects:
        geoms = []
        for i, pts in enumerate(plate_pieces(cfg)):
            assets.append(f'<mesh name="plate_{i:03d}" vertex="{_fmt(pts)}"/>')
            geoms.append(f'<geom name="plate_{i:03d}" type="mesh" mesh="plate_{i:03d}" condim="4" group="3" '
                         f'friction="{pl["friction"]} 0.005 0.0001" solref="0.004 1" rgba="{_fmt(pl["rgba"])}"/>')
        assets.append(f'<mesh name="plate_stl" file="{PARTS_DIR}{pl["stl"]}" scale="0.001 0.001 0.001"/>')
        geoms.append(f'<geom name="plate_visual" type="mesh" mesh="plate_stl" pos="{_fmt([-pl["size"][0] / 2, -pl["size"][1] / 2, 0])}" '
                     f'contype="0" conaffinity="0" group="2" rgba="{_fmt(pl["rgba"])}"/>')
        world.append(f'<body name="plate" pos="{_fmt([*layout["plate"]["xy"], 0.0])}" quat="{_fmt(plate_quat(layout))}">'
                     + "".join(geoms) + "</body>")
        for p in cfg["pegs"]:
            assets.append(f'<mesh name="{p["name"]}_stl" file="{PARTS_DIR}{p["stl"]}" scale="0.001 0.001 0.001"/>')
            assets.append(f'<mesh name="{p["name"]}_chamfer" vertex="{_fmt(peg_chamfer_points(cfg, p["name"]))}"/>')
        world.extend(_peg_body(cfg, name, pose) for name, pose in free_parts(cfg, layout))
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
    xml = xml.replace('meshdir="assets"', f'meshdir="{model_path.parent / "assets"}"').replace(PARTS_DIR, f"{ROOT / 'assets' / 'parts_v2'}/")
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
            self.plate = ident(B, "plate")
            self.parts = [p["name"] for p in self.cfg["pegs"]]                    # the loose ones
            self.part_q = {n: m.jnt_qposadr[ident(J, n + "_free")] for n in self.parts}
            nominal = self.cfg["parts"]["nominal_target"]                      # "the peg" of the generic physics tests
            self.peg, self.peg_q = ident(B, nominal), self.part_q[nominal]
        n = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_NUMERIC, "command_delay_steps")
        self.delay_steps = int(m.numeric_data[m.numeric_adr[n]]) if n >= 0 else 0
        self.reset()

    def place_plate(self, layout):
        self.m.body_pos[self.plate][:2] = layout["plate"]["xy"]
        self.m.body_quat[self.plate] = plate_quat(layout)

    def reset(self, layout=None, width=0.08):
        m, d = self.m, self.d
        layout = layout or place_parts(self.cfg)
        if self.objects:
            self.place_plate(layout)
        mujoco.mj_resetData(m, d)
        d.qpos[self.q_adr] = self.cfg["harness"]["home"]
        d.qpos[self.f_adr] = width / 2
        if self.objects:
            for name, pose in free_parts(self.cfg, layout):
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
