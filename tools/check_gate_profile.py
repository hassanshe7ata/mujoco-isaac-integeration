#!/usr/bin/env python3
"""Safety-factor check of the safety gate's trip thresholds (read-only): is each threshold at most (Franka's own limit) / FACTOR?

    python3 tools/check_gate_profile.py [--factor 1.1]
Rule (owner, 7 Dec 2026): the parameters that may be loosened keep a safety factor of at least 1.1 (the owner first said 1.5, then corrected it to 1.1) against the ORIGINAL Franka condition before tripping,
i.e. threshold <= franka_limit / 1.1. References come from the pinned ASU-FR3 config (build/asu/config/lab_config.py: REFLEX_FORCE, REFLEX_TORQUE = the real
arm's collision reflex; HEAT_GUARD joint_speed_limit = the joint speed limits). Parameters with no Franka reference are listed, not judged.
"""
import argparse
import importlib.util
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--factor", type=float, default=1.1)
    ap.add_argument("--config", default=str(ROOT / "build" / "asu" / "config" / "lab_config.py"))
    a = ap.parse_args()
    spec = importlib.util.spec_from_file_location("lab_config", a.config)
    C = importlib.util.module_from_spec(spec)
    sys.path.insert(0, str(Path(a.config).parent))
    spec.loader.exec_module(C)
    G, F = C.GATE, a.factor
    rows, bad = [], 0
    checks = [("joint_speed_fraction", "of the joint speed limit", 1.0, G["joint_speed_fraction"], "fraction"),
              ("force_trip", "N (real arm collision reflex)", C.REFLEX_FORCE, G["force_trip"], "N"),
              ("ext_torque_trip", "N m (reflex torque)", C.REFLEX_TORQUE, G["ext_torque_trip"], "N m")]
    for name, what, ref, val, unit in checks:
        ceiling = ref / F
        ok = val <= ceiling + 1e-9
        bad += not ok
        rows.append((name, val, ref, ceiling, val and ref / val, ok, what))
    print(f"gate thresholds against the Franka limit, required safety factor {F}:")
    print(f"  {'parameter':22s} {'now':>7s} {'franka':>7s} {'max allowed':>11s} {'factor now':>10s}  verdict")
    for name, val, ref, ceil, fac, ok, what in rows:
        print(f"  {name:22s} {val:7.3f} {ref:7.2f} {ceil:11.3f} {fac:10.2f}  {'OK' if ok else 'ABOVE THE CEILING'}   ({what})")
    print("  no Franka reference (kept as in ASU-FR3, not judged): " + ", ".join(k for k in G if k not in ("joint_speed_fraction", "force_trip", "ext_torque_trip")))
    print("  joint speed limits used by the gate (rad/s):", [round(float(x), 2) for x in C.HEAT_GUARD["joint_speed_limit"]])
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
