"""Mirror the RUNNING ASU stack into the Isaac window (runs in a container next to it, ROS 2 Jazzy).

Listens to the stack's joint states, gripper joints and loose-part poses, computes the body poses with the same MuJoCo
model, and publishes them on /mj/body_tf at 30 Hz for isaac/live_view.py. It sends nothing to the robot, so it works
the same whether the RViz marker or the script is driving. It keeps running while the stack is stopped and restarted
(a new seed moves the block: the staged layout is read again). Stamps are the joint states' own stamps.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "mj"))
from export_model import export_model              # noqa: E402
from world import ARM, World                       # noqa: E402

LAYOUT = ROOT / "build" / "stack" / "scripts" / "peg_scene.json"


def follow_layout(world, seen):
    """Re-read the staged layout if the stack was staged again. Returns the file time it now matches."""
    try:
        stamp = LAYOUT.stat().st_mtime
        if stamp != seen:
            world.reset(json.loads(LAYOUT.read_text())["layout"])
            print("LIVE layout read", flush=True)
        return stamp
    except (OSError, ValueError):                   # being rewritten right now: try again on the next tick
        return seen


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--export-only", action="store_true", help="write the shapes Isaac draws, then exit")
    a = ap.parse_args()
    world = World()
    layout_time = follow_layout(world, None)
    export_model(world, ROOT / "output" / "model.npz")
    if a.export_only:
        return 0

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState
    from tf2_msgs.msg import TFMessage

    rclpy.init()
    node = rclpy.create_node("peg_isaac_bridge")
    best = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    tf_pub = node.create_publisher(TFMessage, "/mj/body_tf", best)
    state = {"stamp": None, "q": None, "fingers": None, "parts": {}}

    def on_joint(m):
        index = {n: i for i, n in enumerate(m.name)}
        if all(n in index for n in ARM):
            state["q"], state["stamp"] = [m.position[index[n]] for n in ARM], m.header.stamp

    def on_tf(m):
        for t in m.transforms:
            if t.child_frame_id.startswith("object/") and t.child_frame_id[7:] in world.parts:
                p, q = t.transform.translation, t.transform.rotation
                state["parts"][t.child_frame_id[7:]] = [p.x, p.y, p.z, q.w, q.x, q.y, q.z]

    node.create_subscription(JointState, "/franka/joint_states", on_joint, best)
    node.create_subscription(JointState, "/franka_gripper/joint_states",
                             lambda m: state.__setitem__("fingers", list(m.position[:2])), best)
    node.create_subscription(TFMessage, "/tf", on_tf, 100)

    names = [mujoco.mj_id2name(world.m, mujoco.mjtObj.mjOBJ_BODY, b) for b in range(world.m.nbody)]
    start, tick, following = time.time(), 0, False
    while True:
        while time.time() < start + tick / 30:
            rclpy.spin_once(node, timeout_sec=0.002)
        tick = max(tick + 1, int((time.time() - start) * 30))
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.0)
        layout_time = follow_layout(world, layout_time)
        if not (state["q"] and state["fingers"] and len(state["parts"]) == len(world.parts)):
            continue
        world.d.qpos[world.q_adr] = state["q"]
        world.d.qpos[world.f_adr] = state["fingers"]
        for name, value in state["parts"].items():
            world.d.qpos[world.part_q[name]:world.part_q[name] + 7] = value
        mujoco.mj_kinematics(world.m, world.d)
        message = TFMessage()
        for b in range(1, world.m.nbody):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = state["stamp"], "world", names[b]
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = map(float, world.d.xpos[b])
            r = t.transform.rotation
            r.w, r.x, r.y, r.z = map(float, world.d.xquat[b])
            message.transforms.append(t)
        tf_pub.publish(message)
        if not following:
            following = True
            print("LIVE mirroring the running stack", flush=True)


if __name__ == "__main__":
    sys.exit(main())
