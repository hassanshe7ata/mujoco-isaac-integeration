"""Where the parts start: on the side table, nominal for seed 0, randomised positions, plate yaw and target peg otherwise.

Layout (also staged to the stack as peg_scene.json and published in /twin/status):
  {seed, plate: {xy, yaw_deg}, pegs: {name: {xy, yaw_deg}}, target: peg name, grasp_yaw_deg, mistake: None | kind}
"""
import numpy as np


def peg_cfg(cfg, name):
    return next(p for p in cfg["pegs"] if p["name"] == name)


def mistake_for(cfg, seed):
    """The scripted mistake of a correction episode (seeds in [first_seed, first_seed + count)), else None."""
    c = cfg["task"]["corrections"]
    if not c["first_seed"] <= seed < c["first_seed"] + c["count"]:
        return None
    return c["kinds"][(seed - c["first_seed"]) % len(c["kinds"])]


def place_parts(cfg, seed=0):
    plate, parts, task = cfg["plate"], cfg["parts"], cfg["task"]
    names = [p["name"] for p in cfg["pegs"]]
    layout = {"seed": seed, "plate": {"xy": list(plate["xy"]), "yaw_deg": plate["yaw_deg"]},
              "pegs": {n: {"xy": list(parts["nominal_xy"][n]), "yaw_deg": 0.0} for n in names},
              "target": parts["nominal_target"], "grasp_yaw_deg": cfg["crisp"]["yaw_deg"], "mistake": mistake_for(cfg, seed)}
    if not seed:
        return layout
    rng = np.random.default_rng(seed)
    (x0, x1), (y0, y1) = parts["area"]["x"], parts["area"]["y"]
    items = [layout["plate"], *layout["pegs"].values()]
    for _ in range(5000):                          # draw all positions together until no two parts are too close
        xy = np.c_[rng.uniform(x0, x1, len(items)), rng.uniform(y0, y1, len(items))]
        gaps = [np.linalg.norm(xy[i] - xy[j]) for i in range(len(items)) for j in range(i)]
        if min(gaps) >= parts["min_gap"]:
            break
    else:
        raise RuntimeError("cannot place the parts: enlarge parts.area or reduce parts.min_gap in config/scene.yaml")
    for item, p in zip(items, xy):
        item["xy"] = [round(float(v), 5) for v in p]
    layout["plate"]["yaw_deg"] = round(float(rng.uniform(-180, 180)), 3)
    for p in layout["pegs"].values():
        p["yaw_deg"] = round(float(rng.uniform(-180, 180)), 3)
    layout["target"] = names[int(rng.integers(len(names)))]
    spread = task["randomize_grasp_yaw_deg"]
    layout["grasp_yaw_deg"] = round(float(cfg["crisp"]["yaw_deg"] + rng.uniform(-spread, spread)), 3)
    return layout


def part_pose(cfg, name, xy, yaw_deg=0.0):
    """qpos of a standing peg resting on the table top (body frame at its centre): x y z, quaternion w x y z."""
    a = np.radians(yaw_deg) / 2
    return [xy[0], xy[1], peg_cfg(cfg, name)["length"] / 2 + 1e-4, np.cos(a), 0.0, 0.0, np.sin(a)]


def plate_quat(layout):
    a = np.radians(layout["plate"]["yaw_deg"]) / 2
    return [np.cos(a), 0.0, 0.0, np.sin(a)]


def hole_world(cfg, layout, name):
    """Hole axis of peg `name` in the MuJoCo frame (x, y) and the plate's top height."""
    plate = cfg["plate"]
    local = np.array(plate["holes"][name]["xy"]) - np.array(plate["size"][:2]) / 2       # STL corner frame -> plate centre
    a = np.radians(layout["plate"]["yaw_deg"])
    R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    return np.array(layout["plate"]["xy"]) + R @ local, plate["size"][2]


def hole_radius(cfg, name):
    """Simulation hole radius: the CAD radius, widened so the radial clearance is at least plate.min_clearance."""
    plate = cfg["plate"]
    return max(plate["holes"][name]["diameter"] / 2, peg_cfg(cfg, name)["radius"] + plate["min_clearance"])


def judge(cfg, layout, poses, start=None):
    """The episode's verdict from the true part poses ({name: (xyz, quat_xyzw)}): the TARGET peg seated in ITS hole.
    success = depth >= task.success_depth, tilt <= task.success_tilt_deg, bottom within the hole's radial play + 1.5 mm.
    Used by the twin (/twin/episode_result) and the scripted demonstrator, so both judge the same way."""
    from scipy.spatial.transform import Rotation
    name = layout["target"]
    if name not in poses:
        return None
    p, task = peg_cfg(cfg, name), cfg["task"]
    position, quat = poses[name]
    axis = Rotation.from_quat(quat).as_matrix()[:, 2]
    bottom = np.asarray(position) - axis * p["length"] / 2
    hole_xy, top = hole_world(cfg, layout, name)
    depth = (top - bottom[2]) * 1000
    radial = float(np.linalg.norm(bottom[:2] - hole_xy) * 1000)
    tilt = float(np.degrees(np.arccos(np.clip(abs(axis[2]), 0, 1))))
    moved = [np.linalg.norm(np.asarray(poses[k][0]) - np.asarray(start[k][0])) for k in poses if k != name and start and k in start]
    ok = bool(depth >= task["success_depth"] * 1000 and tilt <= task["success_tilt_deg"]
              and radial <= (hole_radius(cfg, name) - p["radius"] + 0.0015) * 1000)
    return {"success": ok, "target": name, "colour": p["colour"], "depth_mm": round(float(depth), 2), "tilt_deg": round(tilt, 2),
            "radial_mm": round(radial, 2), "other_parts_moved_mm": round(float(max(moved, default=0.0) * 1000), 2),
            "seed": layout["seed"], "mistake": layout.get("mistake")}


def instruction(cfg, layout):
    """The episode's language instruction, e.g. 'put the orange peg in its hole'."""
    return cfg["task"]["instruction"].format(colour=peg_cfg(cfg, layout["target"])["colour"])
