"""Host side of /twin/reset: brings the stack up for a seed and restarts it when twin_node writes a request.

Plain Python, no ROS (the host has none). Calls run.sh, so it works exactly like the manual commands.
Files in output/twin/: request.json {id, seed} written by twin_node; agent.json {state, seed, request_id, error, since} here.
"""
import argparse
import json
import os
import subprocess
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RUN = ROOT / "output" / "twin"


def write(state, seed, request_id, error=None):
    data = {"state": state, "seed": seed, "request_id": request_id, "error": error, "since": time.time()}
    tmp = RUN / "agent.json.tmp"
    tmp.write_text(json.dumps(data))
    os.replace(tmp, RUN / "agent.json")


def bring_up(seed, request_id):
    write("RESETTING", seed, request_id)
    p = subprocess.run([str(ROOT / "run.sh"), "up", str(seed)], stdin=subprocess.DEVNULL, capture_output=True, text=True)
    out = (p.stdout + p.stderr).strip().splitlines()
    if p.returncode:
        write("DOWN", seed, request_id, error=" | ".join(out[-3:]) or "run.sh up failed")
    else:
        write("UP", seed, request_id)             # twin_node turns UP into READY once joint states flow


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seed", type=int, default=0)
    seed = ap.parse_args().seed
    RUN.mkdir(parents=True, exist_ok=True)
    handled = (json.loads((RUN / "request.json").read_text())["id"] if (RUN / "request.json").exists() else None)
    bring_up(seed, handled)
    print(f"AGENT up, seed {seed}", flush=True)
    while True:
        time.sleep(1)
        try:
            req = json.loads((RUN / "request.json").read_text())
        except (OSError, ValueError):
            continue
        if req["id"] != handled:
            handled = req["id"]
            print(f"AGENT reset request {handled}: seed {req['seed']}", flush=True)
            bring_up(req["seed"], handled)
            print("AGENT reset done", flush=True)


if __name__ == "__main__":
    main()
