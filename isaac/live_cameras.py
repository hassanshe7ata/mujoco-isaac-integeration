"""Headless Isaac Sim live cameras: follows the RUNNING twin and publishes the two camera topics the VLA stack needs.

    ./run.sh cameras            (starts the body-pose bridge too; Ctrl-C stops)
Subscribes /mj/body_tf (crisp/bridge.py, 30 Hz, stamped with the joint state it came from), renders in Isaac and publishes
  /camera/d405/color/image_raw (rgb8 848x480, wrist)   /camera/d435/color/image_raw (rgb8 640x480, overhead = environment camera)
with header.stamp = the joint-state stamp the picture shows, at the speed Isaac renders (about 5-8 Hz for two cameras).
For closed-loop policy tests only. Recording stays two-stage (the replay publishes the same topics: never run both together).
Draws only; it simulates and commands nothing.
"""
import argparse
import json
import sys
import time
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
parser.add_argument("--subframes", type=int, default=4, help="render quality vs speed (1 = fastest)")
args = parser.parse_args()
sys.argv = sys.argv[:1]               # Isaac's Kit parses sys.argv too and rejects our flags

from isaacsim import SimulationApp  # noqa: E402

app = SimulationApp({"headless": True})
sys.path.insert(0, str(Path(__file__).resolve().parent))
try:
    import numpy as np
    from isaacsim.core.utils.extensions import enable_extension

    enable_extension("isaacsim.ros2.bridge")
    for _ in range(10):
        app.update()
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Image
    from tf2_msgs.msg import TFMessage

    from render_stage import CAMERA, ROOT, Cameras, Mirror, load_config, set_quality

    cfg = load_config()
    mirror = Mirror(app, ROOT / "output" / "model.npz")
    set_quality(app, "realtime")
    wrist, env = cfg["camera"], cfg["environment_camera"]
    cams = Cameras({"d405": (CAMERA, (wrist["width"], wrist["height"])), "d435": ("/World/Cameras/environment", (env["width"], env["height"]))})
    stop_file = ROOT / "output" / "live" / "stop"
    for _ in range(3):
        cams.capture(32)

    rclpy.init()
    node = rclpy.create_node("twin_live_cameras")
    pubs = {"d405": node.create_publisher(Image, "/camera/d405/color/image_raw", QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)),
            "d435": node.create_publisher(Image, "/camera/d435/color/image_raw", QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE))}
    snap = {"m": None}
    node.create_subscription(TFMessage, "/mj/body_tf", lambda m: snap.__setitem__("m", m), QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    print("LIVE_CAMERAS ready, waiting for /mj/body_tf", flush=True)

    last, frames, start, ages = None, 0, None, []
    while app.is_running() and not stop_file.exists():
        for _ in range(5):
            rclpy.spin_once(node, timeout_sec=0.002)
        m = snap["m"]
        if m is None:
            app.update()
            continue
        stamp = m.transforms[0].header.stamp
        key = (stamp.sec, stamp.nanosec)
        if key == last:
            rclpy.spin_once(node, timeout_sec=0.005)
            continue
        last = key
        xpos = np.zeros((len(mirror.bodies), 3))
        xquat = np.tile([1.0, 0, 0, 0], (len(mirror.bodies), 1))
        present = []
        for t in m.transforms:
            i = mirror.index.get(t.child_frame_id)
            if i is None:
                continue
            p, r = t.transform.translation, t.transform.rotation
            xpos[i], xquat[i] = (p.x, p.y, p.z), (r.w, r.x, r.y, r.z)
            present.append(i)
        mirror.apply(xpos, xquat, only=present)
        images = cams.capture(args.subframes)
        for name, img in images.items():
            msg = Image()
            msg.header.stamp.sec, msg.header.stamp.nanosec, msg.header.frame_id = stamp.sec, stamp.nanosec, f"{name}_optical_frame"
            msg.height, msg.width, msg.encoding, msg.step = img.shape[0], img.shape[1], "rgb8", img.shape[1] * 3
            msg.data = np.ascontiguousarray(img).tobytes()
            pubs[name].publish(msg)
        start = start or time.time()
        frames += 1
        ages.append(time.time() - (stamp.sec + stamp.nanosec * 1e-9))
        if frames % 25 == 0:
            print(f"LIVE_CAMERAS {frames / (time.time() - start):.1f} Hz, picture age {1000 * np.median(ages[-25:]):.0f} ms", flush=True)
    rate = frames / (time.time() - start) if start else 0.0
    (ROOT / "output" / "live").mkdir(parents=True, exist_ok=True)
    (ROOT / "output" / "live" / "cameras_report.json").write_text(json.dumps(
        {"frames": frames, "rate_hz": rate, "median_age_ms": 1000 * float(np.median(ages)) if ages else None}, indent=1))
    print("LIVE_CAMERAS_OK" if frames else "LIVE_CAMERAS_NOTHING_RECEIVED", flush=True)
    node.destroy_node()
except Exception:
    import traceback

    traceback.print_exc()
    print("LIVE_CAMERAS_FAILED exception", flush=True)
finally:
    app.close()
