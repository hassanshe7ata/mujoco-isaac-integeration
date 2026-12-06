"""Derived table/robot placement (pure Python, usable outside Isaac Sim)."""
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config" / "lab_config.yaml"
STAGE = ROOT / "usd" / "fr3_lab.usda"
ENVIRONMENT = ROOT / "usd" / "lab_environment.usda"


def load_config():
    cfg = yaml.safe_load(CONFIG.read_text())
    wrist = cfg["cameras"]["wrist_d405"]
    if wrist.get("intrinsics"):
        wrist["resolution"] = [wrist["intrinsics"]["width"], wrist["intrinsics"]["height"]]
    return cfg


def side_table_boxes(cfg):
    """The table in front of the arm table as (name, lo, hi, material, grain) boxes, world frame (z = 0 floor).

    Pure Python so that a physics engine can use exactly the same shapes as the picture.
    """
    t = cfg.get("side_table")
    if not t or not t["enabled"]:
        return []
    size, h, th = t["size"], t["height"], t["top_thickness"]
    x0 = compute_layout(cfg)["table_x_max"] + t["gap"]
    y0 = t["center_y"] - size / 2
    x1, y1, cx, cy = x0 + size, y0 + size, x0 + size / 2, t["center_y"]
    rim = (size - t["white_size"]) / 2
    boxes = [
        ("rim_back", (x0, y0, h - th), (x0 + rim, y1, h), "wood", "y"),
        ("rim_front", (x1 - rim, y0, h - th), (x1, y1, h), "wood", "y"),
        ("rim_right", (x0 + rim, y0, h - th), (x1 - rim, y0 + rim, h), "wood", "x"),
        ("rim_left", (x0 + rim, y1 - rim, h - th), (x1 - rim, y1, h), "wood", "x"),
        ("top", (x0 + rim, y0 + rim, h - th), (x1 - rim, y1 - rim, h), "white", None),
    ]
    leg, half = t["leg_size"], t["leg_outer_span"] / 2
    corners_x, corners_y = (cx - half, cx + half - leg), (cy - half, cy + half - leg)
    for i, x in enumerate(corners_x):
        for j, y in enumerate(corners_y):
            boxes.append((f"leg_{i}{j}", (x, y, 0.0), (x + leg, y + leg, h - th), "wood", "z"))
    thick = t["rail_thickness"]
    for kind, z0, z1, d, inset in (
            ("rail", t["rail_bottom"], t["rail_bottom"] + t["rail_height"], thick, (leg - thick) / 2),
            ("apron", h - th - t["apron_height"], h - th, t["apron_thickness"], 0.002)):
        for i, x in enumerate((cx - half + inset, cx + half - inset - d)):        # rails running along y
            boxes.append((f"{kind}_y{i}", (x, cy - half + leg, z0), (x + d, cy + half - leg, z1), "wood", "y"))
        for j, y in enumerate((cy - half + inset, cy + half - inset - d)):        # rails running along x
            boxes.append((f"{kind}_x{j}", (cx - half + leg, y, z0), (cx + half - leg, y + d, z1), "wood", "x"))
    return boxes


def compute_layout(cfg):
    """The robot base axis is the world XY origin; the table is placed around it."""
    t, r = cfg["table"], cfg["robot"]
    x_max = r["clearance_front"] + r["base_front_extent"]
    y_max = r["clearance_right"] + r["base_half_width"]
    return {
        "table_x_min": x_max - t["width"],
        "table_x_max": x_max,
        "table_y_min": y_max - t["length"],
        "table_y_max": y_max,
        "robot_position": (0.0, 0.0, t["height"]),
    }
