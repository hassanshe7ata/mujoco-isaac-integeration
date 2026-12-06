"""Validate a twin_episode_v1 file (see twin/episode_format.md). Returns a list of problems; empty = fine."""
import sys

import numpy as np


def problems(path):
    out = []
    try:
        ep = np.load(path, allow_pickle=False)
    except Exception as exc:  # noqa: BLE001
        return [f"cannot read {path}: {exc}"]
    keys = set(ep.files)
    for k in ("t", "q", "fingers", "seed"):
        if k not in keys:
            out.append(f"missing key {k}")
    if out:
        return out
    n = len(ep["t"])
    if n < 2:
        out.append("fewer than 2 rows")
    if ep["q"].shape != (n, 7):
        out.append(f"q shape {ep['q'].shape}, want ({n}, 7)")
    if ep["fingers"].ndim != 2 or ep["fingers"].shape[0] != n or ep["fingers"].shape[1] not in (1, 2):
        out.append(f"fingers shape {ep['fingers'].shape}, want ({n}, 1 or 2)")
    if not np.all(np.diff(ep["t"]) > 0):
        out.append("t is not strictly increasing")
    elif np.diff(ep["t"]).max() > 0.2:
        out.append(f"gap of {np.diff(ep['t']).max():.2f} s between rows (recorder stalled?)")
    if not np.isfinite(ep["q"]).all():
        out.append("q has NaN or inf")
    if ("parts" in keys) != ("part_names" in keys):
        out.append("parts and part_names go together")
    elif "parts" in keys and ep["parts"].shape != (n, len(ep["part_names"]), 7):
        out.append(f"parts shape {ep['parts'].shape}, want ({n}, {len(ep['part_names'])}, 7)")
    return out


if __name__ == "__main__":
    p = problems(sys.argv[1])
    print("\n".join(p) if p else "OK")
    sys.exit(1 if p else 0)
