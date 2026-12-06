"""Reference stage-1 recorder (ROS 2, container): writes a twin_episode_v1 file (twin/episode_format.md) from the live twin.

    python3 twin/record_states.py OUT.npz SECONDS        (the VLA stack's own recorder does the same job with its own rows)
Samples the newest joint, finger and part values at 30 Hz. Stamps are wall time at sampling. Needs the twin up (serve.sh).
"""
import json
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from tf2_msgs.msg import TFMessage

ARM = [f"fr3_joint{i}" for i in range(1, 8)]
LAYOUT = Path(__file__).resolve().parents[1] / "build" / "stack" / "scripts" / "peg_scene.json"


def main(out, seconds, rate=30.0):
    rclpy.init()
    node = rclpy.create_node("twin_state_recorder")
    best = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
    cur = {"q": None, "f": None, "parts": {}}

    def on_arm(m):
        i = {n: k for k, n in enumerate(m.name)}
        if all(n in i for n in ARM):
            cur["q"] = [m.position[i[n]] for n in ARM]

    def on_tf(m):
        for t in m.transforms:
            if t.child_frame_id.startswith("object/"):
                p, q = t.transform.translation, t.transform.rotation
                cur["parts"][t.child_frame_id[7:]] = [p.x, p.y, p.z, q.w, q.x, q.y, q.z]

    node.create_subscription(JointState, "/franka/joint_states", on_arm, best)
    node.create_subscription(JointState, "/franka_gripper/joint_states", lambda m: cur.__setitem__("f", list(m.position[:2])), best)
    node.create_subscription(TFMessage, "/tf", on_tf, 100)
    seed = json.loads(LAYOUT.read_text())["seed"]
    while cur["q"] is None or cur["f"] is None or not cur["parts"]:
        rclpy.spin_once(node, timeout_sec=0.1)
    names = sorted(cur["parts"])
    t, q, f, parts = [], [], [], []
    start = time.time()
    while time.time() - start < seconds:
        tick = start + len(t) / rate
        while time.time() < tick:
            rclpy.spin_once(node, timeout_sec=0.002)
        t.append(time.time()); q.append(cur["q"]); f.append(cur["f"]); parts.append([cur["parts"][n] for n in names])
    np.savez(out, t=np.array(t), q=np.array(q), fingers=np.array(f), seed=np.array(seed), part_names=np.array(names),
             parts=np.array(parts))
    print(f"RECORDED {len(t)} rows, seed {seed}, parts {names} -> {out}", flush=True)


if __name__ == "__main__":
    main(sys.argv[1], float(sys.argv[2]))
