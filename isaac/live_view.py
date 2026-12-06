"""The Isaac Sim window: follows the MuJoCo stack until it is closed, with a second viewport on the wrist camera.

Draws only. It applies the newest body poses from /mj/body_tf (crisp/bridge.py); it simulates and commands nothing.
"""
import argparse
import json
import sys
import time
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
parser.add_argument("--view", default="environment", choices=["environment", "overview", "closeup"], help="main viewport camera")
parser.add_argument("--no-wrist", action="store_true", help="no wrist viewport (faster)")
args = parser.parse_args()

from isaacsim import SimulationApp  # noqa: E402

# Without these two settings the window draws the camera and the meshes from different moments while things move:
# in the wrist view the gripper, rigid to that camera, jumped about. Isaac now waits for each picture to be complete.
SYNC = ["--/app/hydraEngine/waitIdle=true", "--/app/updateOrder/checkForHydraRenderComplete=1000"]
app = SimulationApp({"headless": False, "width": 1600, "height": 900, "extra_args": SYNC})
sys.path.insert(0, str(Path(__file__).resolve().parent))

try:
    import numpy as np
    from isaacsim.core.utils.extensions import enable_extension

    enable_extension("isaacsim.ros2.bridge")                 # makes Isaac's bundled ROS 2 libraries importable
    for _ in range(10):
        app.update()
    import omni.timeline
    import rclpy
    from omni.kit.viewport.utility import create_viewport_window, get_active_viewport
    from pxr import UsdGeom
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from tf2_msgs.msg import TFMessage

    from render_stage import ROOT, Mirror

    mirror = Mirror(app, ROOT / "output" / "model.npz")
    stop_file = ROOT / "output" / "live" / "stop"
    get_active_viewport().camera_path = f"/World/Cameras/{args.view}"
    timeline = omni.timeline.get_timeline_interface()
    wrist_camera = mirror.free_wrist_camera()
    hand = mirror.index["hand"]
    model = np.load(ROOT / "output" / "model.npz")
    current = (model["xpos"][hand].copy(), model["xquat"][hand].copy())      # hand pose the meshes have now
    drawn = current                                                          # ... and had in the last update
    mirror.place_wrist(*current)
    if not args.no_wrist:
        import omni.ui as ui

        wrist_window = create_viewport_window("Wrist camera", width=500, height=320, camera_path=wrist_camera)
        for _ in range(10):
            app.update()
        ui.Workspace.get_window("Wrist camera").dock_in(ui.Workspace.get_window("Viewport"), ui.DockPosition.RIGHT, 0.45)
    for _ in range(30):
        app.update()

    if not rclpy.ok():
        rclpy.init()
    node = rclpy.create_node("isaac_renderer")
    state = {"snapshot": None}
    node.create_subscription(TFMessage, "/mj/body_tf", lambda m: state.__setitem__("snapshot", m),
                             QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
    print("LIVE Isaac ready", flush=True)

    shown, frames, last, newest, first = 0, 0, None, None, None
    while app.is_running() and not stop_file.exists():
        if timeline.is_playing():                            # nothing is simulated here: undo an accidental Play
            timeline.stop()
        mirror.place_wrist(*drawn)                           # CAMERA LAG: one update behind the meshes, on purpose
        app.update()
        drawn = current
        frames += 1
        for _ in range(5):                                   # drain: only the newest snapshot matters
            rclpy.spin_once(node, timeout_sec=0.0)
        message = state["snapshot"]
        if message is None:
            continue
        stamp = message.transforms[0].header.stamp
        key = (stamp.sec, stamp.nanosec)
        if key == last:
            continue
        last = key
        xpos = np.zeros((len(mirror.bodies), 3))
        xquat = np.tile([1.0, 0, 0, 0], (len(mirror.bodies), 1))
        present = []
        for t in message.transforms:
            i = mirror.index.get(t.child_frame_id)
            if i is None:
                continue
            p, r = t.transform.translation, t.transform.rotation
            xpos[i], xquat[i] = (p.x, p.y, p.z), (r.w, r.x, r.y, r.z)       # ROS stores x y z w by name
            present.append(i)
        mirror.apply(xpos, xquat, only=present)
        if hand in present:
            current = (xpos[hand].copy(), xquat[hand].copy())
        newest = (xpos, xquat, present, time.time())
        shown += 1
        first = first or (time.time(), frames)
    if shown > 1:
        cache = UsdGeom.XformCache()
        worst = float(max(np.abs(np.array(cache.GetLocalToWorldTransform(
            mirror.stage.GetPrimAtPath(f"/World/mj/{mirror.bodies[i]}")).ExtractTranslation())
            - (newest[0][i] + np.array(mirror.cfg["isaac_offset"]))).max() for i in newest[2] if i in mirror.ops))
        seconds = max(newest[3] - first[0], 1e-6)
        report = {"snapshots_shown": shown, "wrist_viewport": not args.no_wrist,
                  "window_frames_per_second": round((frames - first[1]) / seconds, 1), "final_pose_error_m": worst}
        stop_file.parent.mkdir(parents=True, exist_ok=True)
        (stop_file.parent / "window_report.json").write_text(json.dumps(report, indent=2))
        print("LIVE_WINDOW_REPORT", json.dumps(report), flush=True)
    print("LIVE_OK" if shown else "LIVE_NOTHING_RECEIVED", flush=True)
    node.destroy_node()
except Exception:
    import traceback

    traceback.print_exc()
    print("LIVE_FAILED exception", flush=True)
    sys.stderr.flush()
finally:
    app.close()
