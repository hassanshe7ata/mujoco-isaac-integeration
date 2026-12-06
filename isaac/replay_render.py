"""Stage 2, part 2 (Isaac Sim, headless, no physics): body poses -> RGB pictures of both cameras, one per recorded row.

    ./run.sh replay EPISODE.npz            (this script is called by it; poses come from crisp/replay_poses.py)
Writes OUT/d405/NNNNNN.png (wrist, 848x480), OUT/d435/NNNNNN.png (overhead = environment camera, 640x480),
OUT/index.json [{frame, t}] with the recorded stamps, OUT/report.json.
"""
import argparse
import json
import sys
import time
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("poses")
parser.add_argument("out")
parser.add_argument("--max-frames", type=int, default=0)
parser.add_argument("--quality", choices=["realtime", "path"], default="realtime")
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})
sys.path.insert(0, str(Path(__file__).resolve().parent))
ok = False
try:
    import cv2
    import numpy as np

    from render_stage import CAMERA, ROOT, Cameras, Mirror, load_config, set_quality

    poses = np.load(args.poses)
    cfg = load_config()
    mirror = Mirror(app, ROOT / "output" / "model.npz")
    subframes = set_quality(app, args.quality)
    wrist, env = cfg["camera"], cfg["environment_camera"]
    cams = Cameras({"d405": (CAMERA, (wrist["width"], wrist["height"])),
                    "d435": ("/World/Cameras/environment", (env["width"], env["height"]))})
    assert not mirror.physics_prims(), "the render stage must have no physics"
    out = Path(args.out)
    for sub in ("d405", "d435"):
        (out / sub).mkdir(parents=True, exist_ok=True)
        for old in (out / sub).glob("*.png"):
            old.unlink()
    n = len(poses["t"]) if not args.max_frames else min(args.max_frames, len(poses["t"]))
    mirror.apply(poses["xpos"][0], poses["xquat"][0])
    for _ in range(3):                                   # warm-up: first pictures after loading are not final
        cams.capture(32)
    index, pose_error, start = [], 0.0, time.time()
    for i in range(n):
        mirror.apply(poses["xpos"][i], poses["xquat"][i])
        images = cams.capture(subframes)
        for name, img in images.items():
            cv2.imwrite(str(out / name / f"{i:06d}.png"), cv2.cvtColor(img, cv2.COLOR_RGB2BGR))
        index.append({"frame": i, "t": float(poses["t"][i])})
        if i % 60 == 0:
            pose_error = max(pose_error, *mirror.pose_error(poses["xpos"][i], poses["xquat"][i]))
            print(f"RENDER frame {i}/{n}", flush=True)
    fps = n / (time.time() - start)
    (out / "index.json").write_text(json.dumps(index))
    (out / "report.json").write_text(json.dumps({"frames": n, "render_fps": fps, "max_pose_error": pose_error, "quality": args.quality,
                                                 "seed": int(poses["seed"]), "wrist": [wrist["width"], wrist["height"]],
                                                 "overhead": [env["width"], env["height"]]}, indent=1))
    ok = pose_error < 1e-6 and len(list((out / "d405").glob("*.png"))) == n == len(list((out / "d435").glob("*.png")))
    print(f"RENDER speed {fps:.1f} frames/s (two cameras), pose error {pose_error:.1e}", flush=True)
    print("RENDER_OK" if ok else "RENDER_FAILED", out, flush=True)
except Exception:
    import traceback

    traceback.print_exc()
    print("RENDER_FAILED exception", flush=True)
finally:
    app.close()
sys.exit(0 if ok else 1)
