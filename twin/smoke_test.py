"""Live check of the /twin/* interface against a running `scripts/serve.sh`. Resets to a second seed and back.
Run: ./run.sh smoke   (about 3-9 minutes because of two restarts; --no-reset skips them)"""
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from twin_client import TwinClient, TwinError  # noqa: E402

results = []


def check(name, ok, detail=""):
    results.append(ok)
    print(("PASS " if ok else "FAIL ") + name, detail, flush=True)


t = TwinClient()
s = t.status()
check("status READY", s["state"] == "READY", json.dumps(s))
h = t.health()
bad = {k: v for k, v in h["topics"].items() if v["required"] and not v["ok"]}
check("health ok", h["ok"], json.dumps(bad))
time.sleep(1)
r = t.episode_result()
check("episode_result computed, peg not in the hole", r["success"] is False and r["radial_mm"] > 50, json.dumps(r))
try:
    t.reset(-1)
    check("bad seed rejected", False)
except TwinError as e:
    check("bad seed rejected", "seed" in str(e), str(e))
if "--no-reset" not in sys.argv:
    first = t.status()["seed"]
    other = 3 if first != 3 else 4
    t0 = time.time()
    t.reset(other)
    s = t.status()
    check(f"reset to seed {other}", s["state"] == "READY" and s["seed"] == other, f"{time.time() - t0:.0f} s")
    check("episode_result seed follows", t.episode_result()["seed"] == other)
    t.reset(first)
    check(f"reset back to seed {first}", t.status()["seed"] == first)
sys.exit(0 if all(results) else 1)
