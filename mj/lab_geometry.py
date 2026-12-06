"""The table area for MuJoCo, taken from the code that draws it in Isaac (isaac/lab/lab_environment.py).

Recorder stands in for the USD builder and keeps every shape the drawing code marks as collidable, so both
programs get the same boxes from config/lab_config.yaml. Nothing here needs Isaac Sim or pxr.
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "isaac" / "lab"))
import lab_environment                                                      # noqa: E402
from layout import compute_layout, load_config as load_lab_config           # noqa: E402

COLOURS = {"wood": (0.25, 0.09, 0.04), "side_wood": (0.45, 0.16, 0.05), "side_white": (0.80, 0.81, 0.82),
           "white_top": (0.78, 0.78, 0.77), "black_plastic": (0.02, 0.02, 0.02), "black_gloss": (0.01, 0.01, 0.01),
           "yellow": (0.80, 0.52, 0.01), "red": (0.50, 0.01, 0.01), "metal": (0.55, 0.55, 0.56), "orange": (0.70, 0.13, 0.01)}


class Recorder:
    def __init__(self):
        self.groups, self.shapes = {}, []

    def material(self, *args, **kwargs):
        pass

    def cable(self, *args, **kwargs):
        pass                                     # loose cables are drawn only, as in Isaac

    def mesh(self, *args, **kwargs):
        raise NotImplementedError("a collidable mesh appeared in the table area: add it to mj/lab_geometry.py")

    def group(self, path, pos=None, yaw_deg=0.0):
        if pos is not None or yaw_deg:
            self.groups[path] = (np.array(pos if pos is not None else (0, 0, 0), float), float(yaw_deg))

    def _world(self, path, center):
        yaw, center = 0.0, np.array(center, float)
        for prefix, (pos, angle) in self.groups.items():
            if path.startswith(prefix + "/"):
                a = np.radians(angle)
                center = pos + np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]]) @ center
                yaw += angle
        return center, yaw

    def box(self, path, lo, hi, mat, collide=False, **kwargs):
        if collide:
            center, yaw = self._world(path, (np.array(lo, float) + hi) / 2)
            self.shapes.append({"name": path, "kind": "box", "center": center, "half": (np.array(hi, float) - lo) / 2,
                                "yaw_deg": yaw, "material": mat})

    def cbox(self, path, center, size, mat, **kwargs):
        c, s = np.array(center, float), np.array(size, float)
        self.box(path, c - s / 2, c + s / 2, mat, **kwargs)

    def cylinder(self, path, center, radius, height, mat, axis="Z", collide=False):
        if collide:
            center, yaw = self._world(path, center)
            self.shapes.append({"name": path, "kind": "cylinder", "center": center, "half": (radius, height / 2),
                                "axis": axis, "yaw_deg": yaw, "material": mat})


def table_area(lab_cfg=None):
    """Collidable shapes of the arm table, what stands on and under it, the side table and the floor.

    World frame of the lab (z = 0 floor).
    """
    cfg = lab_cfg or load_lab_config()
    b = Recorder()
    b.box("Floor/slab", (-2.0, -3.0, -0.10), (2.0, 2.0, 0.0), "metal", collide=True)
    lab_environment._table(b, cfg, compute_layout(cfg))
    lab_environment._table_props(b, cfg)
    lab_environment._side_table(b, cfg)
    lab_environment._shelf_props(b, cfg)
    return b.shapes
