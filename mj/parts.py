"""Where the parts start: on the side table, nominal for seed 0, randomised positions and orientations otherwise."""
import numpy as np


def place_parts(cfg, seed=0):
    peg, block, parts, task = cfg["peg"], cfg["block"], cfg["parts"], cfg["task"]
    spares = [{"name": s["name"], "xy": list(s["xy"]), "yaw_deg": s["yaw_deg"], "lying": s["lying"]} for s in parts["spares"]]
    layout = {"seed": seed, "peg": {"xy": list(peg["xy"])}, "block": {"xy": list(block["xy"]), "yaw_deg": block["yaw_deg"]},
              "spares": spares, "grasp_yaw_deg": cfg["crisp"]["yaw_deg"]}
    if not seed:
        return layout
    rng = np.random.default_rng(seed)
    (x0, x1), (y0, y1) = parts["area"]["x"], parts["area"]["y"]
    items = [layout["peg"], layout["block"], *spares]
    for _ in range(1000):                          # draw all positions together until no two parts are too close
        xy = np.c_[rng.uniform(x0, x1, len(items)), rng.uniform(y0, y1, len(items))]
        gaps = [np.linalg.norm(xy[i] - xy[j]) for i in range(len(items)) for j in range(i)]
        if min(gaps) >= parts["min_gap"]:
            break
    else:
        raise RuntimeError("cannot place the parts: enlarge parts.area or reduce parts.min_gap in config/scene.yaml")
    for item, p in zip(items, xy):
        item["xy"] = [round(float(v), 5) for v in p]
    layout["block"]["yaw_deg"] = round(float(rng.uniform(-180, 180)), 3)
    for s in spares:
        s["yaw_deg"], s["lying"] = round(float(rng.uniform(-180, 180)), 3), bool(rng.random() < 0.6)
    spread = task["randomize_grasp_yaw_deg"]
    layout["grasp_yaw_deg"] = round(float(cfg["crisp"]["yaw_deg"] + rng.uniform(-spread, spread)), 3)
    return layout


def part_pose(cfg, xy, yaw_deg=0.0, lying=False):
    """qpos of a free peg-shaped part resting on the table top: x y z, quaternion w x y z."""
    p = cfg["peg"]
    a = np.radians(yaw_deg) / 2
    if not lying:
        return [xy[0], xy[1], p["length"] / 2 + 1e-4, np.cos(a), 0.0, 0.0, np.sin(a)]
    c = np.cos(np.pi / 4)                          # axis horizontal (90 deg about y), then turned by yaw about z
    return [xy[0], xy[1], p["radius"] + 1e-4, c * np.cos(a), -c * np.sin(a), c * np.cos(a), c * np.sin(a)]
