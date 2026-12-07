#!/usr/bin/env python3
"""Export the task parts as watertight STL (millimetres) from config/scene.yaml: the red peg and the blue block with the chamfered hole.
    python3 tools/export_part_stl.py            -> assets/parts/peg.stl, assets/parts/hole_block.stl
The simulation builds these parts from the same numbers (mj/world.py: block_wedges, _peg_body); there is no separate CAD file, and the sizes are
[assumed] values (see config/scene.yaml). Frames: peg = cylinder axis along z, centred at the origin; block = bottom face at z=0, hole axis through the
centre, top face at z=height. Checks watertightness (each edge in exactly two triangles) and the volume before writing.
"""
import struct
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]


def write_stl(path, tris, name):
    tris = np.asarray(tris, float)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    with open(path, "wb") as f:
        f.write(name.encode().ljust(80, b" ")[:80])
        f.write(struct.pack("<I", len(tris)))
        for t, nn in zip(tris, n):
            f.write(struct.pack("<12fH", *nn, *t.ravel(), 0))


def check(tris, expect_mm3, tol):
    t = np.asarray(tris, float)
    key = lambda v: tuple(np.round(v, 6))                                # noqa: E731
    edges = {}
    for tri in t:
        for a, b in ((0, 1), (1, 2), (2, 0)):
            e = tuple(sorted((key(tri[a]), key(tri[b]))))
            edges[e] = edges.get(e, 0) + 1
    watertight = all(c == 2 for c in edges.values())
    vol = float(np.einsum("ij,ij->i", t[:, 0], np.cross(t[:, 1], t[:, 2])).sum() / 6)   # signed volume: > 0 means outward normals
    return watertight, vol, abs(vol - expect_mm3) <= tol * expect_mm3


def peg(p, segs=96):
    r, h = p["radius"] * 1000, p["length"] * 1000
    a = 2 * np.pi * np.arange(segs) / segs
    ring = np.stack([r * np.cos(a), r * np.sin(a)], 1)
    tris = []
    for i in range(segs):
        j = (i + 1) % segs
        (x0, y0), (x1, y1) = ring[i], ring[j]
        tris += [[(x0, y0, -h / 2), (x1, y1, -h / 2), (x1, y1, h / 2)], [(x0, y0, -h / 2), (x1, y1, h / 2), (x0, y0, h / 2)]]
        tris += [[(0, 0, h / 2), (x0, y0, h / 2), (x1, y1, h / 2)], [(0, 0, -h / 2), (x1, y1, -h / 2), (x0, y0, -h / 2)]]
    return tris, np.pi * r * r * h


def block(b):
    half, H, ch, n = b["size"][0] * 500, b["size"][2] * 1000, b["chamfer"] * 1000, b["segments"]
    inner = b["hole_radius"] * 1000 / np.cos(np.pi / n)
    top_r = inner + ch / np.cos(np.pi / n)
    ang = 2 * np.pi * np.arange(n) / n
    u = np.stack([np.cos(ang), np.sin(ang)], 1)
    outer = u * (half / np.abs(u).max(1, keepdims=True))
    P = lambda xy, z: (xy[0], xy[1], z)                                    # noqa: E731
    tris = []
    for i in range(n):
        j = (i + 1) % n
        o0, o1, in0, in1, tp0, tp1 = outer[i], outer[j], u[i] * inner, u[j] * inner, u[i] * top_r, u[j] * top_r
        tris += [[P(o0, 0), P(in1, 0), P(o1, 0)], [P(o0, 0), P(in0, 0), P(in1, 0)]]                       # bottom face (faces down)
        tris += [[P(o0, H), P(o1, H), P(tp1, H)], [P(o0, H), P(tp1, H), P(tp0, H)]]                       # top face
        tris += [[P(tp0, H), P(tp1, H), P(in1, H - ch)], [P(tp0, H), P(in1, H - ch), P(in0, H - ch)]]       # chamfer
        tris += [[P(in0, H - ch), P(in1, H - ch), P(in1, 0)], [P(in0, H - ch), P(in1, 0), P(in0, 0)]]       # hole wall (faces the axis)
        tris += [[P(o0, 0), P(o1, 0), P(o1, H)], [P(o0, 0), P(o1, H), P(o0, H)]]                           # outer side
    hole_area = n * inner * inner * np.sin(2 * np.pi / n) / 2
    return tris, (4 * half * half - hole_area) * H


def main():
    cfg = yaml.safe_load((ROOT / "config" / "scene.yaml").read_text())
    out = ROOT / "assets" / "parts"
    out.mkdir(parents=True, exist_ok=True)
    ok = True
    for name, (tris, approx) in (("peg", peg(cfg["peg"])), ("hole_block", block(cfg["block"]))):
        wt, vol, close = check(tris, approx, 0.03)
        ok &= wt and vol > 0 and close
        write_stl(out / f"{name}.stl", tris, f"{name} generated from config/scene.yaml, mm")
        print(f"{'PASS' if wt and vol > 0 and close else 'FAIL'} {name}.stl: {len(tris)} triangles, watertight={wt}, volume {vol:.0f} mm3 (expected ~{approx:.0f})")
        v = np.asarray(tris).reshape(-1, 3)
        print(f"     size mm: {np.round(v.max(0) - v.min(0), 3).tolist()}")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
