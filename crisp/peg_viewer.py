"""MuJoCo window for manual control of the RUNNING stack (inside the stack container; ./run.sh manual mujoco).

The window is a mirror of the simulation with one extra thing: a green target you can drag. The target is turned into
CRISP targets with ASU's workspace clamp and speed limits, so it passes the same safety gate as every other script.

  Ctrl + right-drag   move the target (it is already selected; add Shift for the other plane)
  Ctrl + left-drag    turn the hand (tilt is limited)
  left / right drag, wheel   move the view
  ,  grasp (close with force)        .  open the hand
Close the window to stop; the arm then holds where it is. Run only ONE target script at a time.
"""
import argparse
import importlib
import json
import os
import threading
import time
from pathlib import Path

os.environ.pop("MUJOCO_GL", None)                      # a window, not off-screen rendering

import mujoco                                          # noqa: E402
import mujoco.viewer                                   # noqa: E402
import numpy as np                                     # noqa: E402
from scipy.spatial.transform import Rotation           # noqa: E402

import lab_common as L                                 # noqa: E402
import lab_config as C                                 # noqa: E402
from peg_task import CFG, Gripper                      # noqa: E402

RVIZ_GOAL = importlib.import_module("09_rviz_goal")    # ASU's tilt limit and marker orientation convention
SCENE = Path(__file__).resolve().parents[1] / "models" / "scene_peg_view.xml"
DT = 1.0 / C.PUBLISH_HZ


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--max-tilt", type=float, default=15.0)
    ap.add_argument("--duration", type=float, default=0.0, help="seconds (0 = until the window is closed)")
    L.add_common_args(ap)
    a = ap.parse_args()
    model = mujoco.MjModel.from_xml_path(str(SCENE))
    data = mujoco.MjData(model)
    ident = lambda kind, name: mujoco.mj_name2id(model, kind, name)
    body, joint = mujoco.mjtObj.mjOBJ_BODY, mujoco.mjtObj.mjOBJ_JOINT
    target_body = ident(body, "manual_target")
    mocap = model.body_mocapid[target_body]
    adr = lambda name: model.jnt_qposadr[ident(joint, name)]
    arm = [adr(n) for n in C.JOINT_NAMES]
    fingers = [adr("fr3_finger_joint1"), adr("fr3_finger_joint2")]
    parts = {n: adr(n + "_free") for n in CFG["layout"]["pegs"]}
    plate = ident(body, "plate")

    with L.session(a, "peg_viewer.py") as (r, _):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
        from tf2_msgs.msg import TFMessage

        state = {"q": None, "fingers": None, "parts": {}}

        def on_joint(m):
            index = {n: i for i, n in enumerate(m.name)}
            if all(n in index for n in C.JOINT_NAMES):
                state["q"] = [m.position[index[n]] for n in C.JOINT_NAMES]

        def on_tf(m):
            for t in m.transforms:
                name = t.child_frame_id[7:]
                if t.child_frame_id.startswith("object/") and name in parts:
                    p, q = t.transform.translation, t.transform.rotation
                    state["parts"][name] = [p.x, p.y, p.z, q.w, q.x, q.y, q.z]

        best = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        r.node.create_subscription(JointState, C.JOINT_STATE_TOPIC, on_joint, best)
        r.node.create_subscription(JointState, "franka_gripper/joint_states",
                                   lambda m: state.__setitem__("fingers", list(m.position[:2])), best)
        r.node.create_subscription(TFMessage, "/tf", on_tf, 100)

        hand, busy = Gripper(r.node), threading.Lock()

        def gripper(action):
            def run():
                if busy.acquire(blocking=False):
                    try:
                        if action == "grasp":
                            ok = hand.grasp(2 * next(p for p in CFG["pegs"] if p["name"] == CFG["layout"]["target"])["radius"], CFG["task"]["grip_force"])
                            print("GRIPPER grasp", "holding a peg" if ok else "closed on nothing or something else", flush=True)
                        else:
                            hand.move(CFG["task"]["open_width"])
                            print("GRIPPER open", flush=True)
                    except Exception as exc:  # noqa: BLE001
                        print("GRIPPER failed:", exc, flush=True)
                    finally:
                        busy.release()
            threading.Thread(target=run, daemon=True).start()

        def key(code):
            if code == ord(","):
                gripper("grasp")
            elif code == ord("."):
                gripper("open")

        end = time.time() + 20
        while state["q"] is None and time.time() < end:
            time.sleep(0.05)
        start = r.target_pose
        data.mocap_pos[mocap] = start.position
        data.mocap_quat[mocap] = np.roll(RVIZ_GOAL.marker_quat(start.orientation), 1)       # xyzw -> wxyz
        model.body_pos[plate][:2] = CFG["layout"]["plate"]["xy"]
        a = np.radians(CFG["layout"]["plate"]["yaw_deg"]) / 2
        model.body_quat[plate] = [np.cos(a), 0.0, 0.0, np.sin(a)]

        with mujoco.viewer.launch_passive(model, data, key_callback=key, show_left_ui=False, show_right_ui=False) as viewer:
            with viewer.lock():
                viewer.cam.lookat[:] = start.position
                viewer.cam.distance, viewer.cam.azimuth, viewer.cam.elevation = 1.5, 150.0, -25.0
                viewer.perturb.select = target_body
            print("MANUAL ready: drag the green target in the MuJoCo window", flush=True)
            t0, k, last_print = time.perf_counter(), 0, 0.0
            while viewer.is_running() and (not a.duration or time.perf_counter() - t0 < a.duration):
                k += 1
                with viewer.lock():
                    if state["q"] is not None:
                        data.qpos[arm] = state["q"]
                    if state["fingers"] is not None:
                        data.qpos[fingers] = state["fingers"]
                    for name, value in state["parts"].items():
                        data.qpos[parts[name]:parts[name] + 7] = value
                    mujoco.mjv_applyPerturbPose(model, data, viewer.perturb, 0)
                    wanted = Rotation.from_quat(np.roll(data.mocap_quat[mocap], -1)) * C.DOWN
                    tool, tilted = RVIZ_GOAL.limit_tilt(wanted, a.max_tilt)
                    goal = C.clamp_to_workspace(np.array(data.mocap_pos[mocap]))
                    if not viewer.perturb.active:                      # let go: the target snaps back inside the limits
                        data.mocap_pos[mocap] = goal
                        data.mocap_quat[mocap] = np.roll(RVIZ_GOAL.marker_quat(tool), 1)
                    mujoco.mj_forward(model, data)
                viewer.sync()
                current = r.target_pose
                step = goal - np.array(current.position)
                distance = float(np.linalg.norm(step))
                if distance > a.lin_speed * DT:
                    step *= a.lin_speed * DT / distance
                turn = (current.orientation.inv() * tool).as_rotvec()
                angle = float(np.linalg.norm(turn))
                if angle > a.ang_speed * DT:
                    turn *= a.ang_speed * DT / angle
                r.set_target(pose=L.Pose(C.clamp_to_workspace(np.array(current.position) + step),
                                         current.orientation * Rotation.from_rotvec(turn)))
                now = time.perf_counter() - t0
                if now - last_print >= 2.0:
                    last_print = now
                    print(f"goal {np.round(goal, 3)}  hand at {np.round(r.end_effector_pose.position, 3)}", flush=True)
                time.sleep(max(0.0, t0 + k * DT - time.perf_counter()))
            print("MANUAL done", flush=True)


if __name__ == "__main__":
    main()
