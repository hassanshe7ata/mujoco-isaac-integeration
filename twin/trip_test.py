"""Force a safety-gate trip by publishing straight to the trajectory controller (bypassing the gate), then watch /twin/status.
Run: ./run.sh trip   (the stack is left TRIPPED: recover with /twin/reset, see twin_client.reset)"""
import sys
import time
from pathlib import Path

import rclpy
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

sys.path.insert(0, str(Path(__file__).resolve().parent))
from twin_client import TwinClient  # noqa: E402

t = TwinClient()
print("before:", t.status()["state"], flush=True)
pub = t.node.create_publisher(JointTrajectory, "/joint_trajectory_controller/joint_trajectory", 10)
time.sleep(1.0)
msg = JointTrajectory(joint_names=[f"fr3_joint{i}" for i in range(1, 8)])
msg.points = [JointTrajectoryPoint(positions=[0.0, -0.4, 0.0, -2.2, 0.0, 2.0, 0.7], time_from_start=rclpy.duration.Duration(seconds=3).to_msg())]
pub.publish(msg)
end, state = time.time() + 20, None
while time.time() < end:
    s = t.status()
    if s["state"] != state:
        state = s["state"]
        print(f"+{20 - (end - time.time()):.1f}s state {state} gate {s['gate']}", flush=True)
    if state == "TRIPPED":
        break
    time.sleep(0.5)
print("TRIP_RESULT", "TRIPPED seen" if state == "TRIPPED" else f"no trip, state {state}")
