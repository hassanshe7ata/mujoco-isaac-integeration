"""ROS 2 side of isaac/replay_render.py --publish (runs inside Isaac Sim's Python, its bundled ROS 2 Jazzy).

Topics (domain 89, the same network as the twin and the VLA container):
  /camera/d405/color/image_raw     sensor_msgs/Image rgb8   wrist
  /camera/d435/color/image_raw     sensor_msgs/Image rgb8   overhead
  /replay/joint_states             sensor_msgs/JointState   fr3_joint1..7, fr3_finger_joint1, fr3_finger_joint2 (recorded stamps)
  /replay/status                   std_msgs/String JSON     {"state": START|ROW|DONE, "episode", "row", "rows", "t", "seed", "task", "tripped", "result"}
  /replay/ack                      std_msgs/UInt32          from the recorder: "row k stored"; the next row waits for it
All reliable, keep-last 10. Image and joint-state stamps of row k are the recorded stamp t[k].
"""
import json
import time

import numpy as np

ARM = [f"fr3_joint{i}" for i in range(1, 8)]


class Publisher:
    def __init__(self, app, poses, episode):
        from isaacsim.core.utils.extensions import enable_extension

        enable_extension("isaacsim.ros2.bridge")                 # makes Isaac's bundled ROS 2 libraries importable
        for _ in range(10):
            app.update()
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Image, JointState
        from std_msgs.msg import String, UInt32

        if not rclpy.ok():
            rclpy.init()
        self.rclpy, self.Image, self.JointState, self.String = rclpy, Image, JointState, String
        self.node = rclpy.create_node("twin_replay")
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pubs = {"d405": self.node.create_publisher(Image, "/camera/d405/color/image_raw", qos),
                     "d435": self.node.create_publisher(Image, "/camera/d435/color/image_raw", qos)}
        self.joint_pub = self.node.create_publisher(JointState, "/replay/joint_states", qos)
        self.status_pub = self.node.create_publisher(String, "/replay/status", qos)
        self.acks = []
        self.node.create_subscription(UInt32, "/replay/ack", lambda m: self.acks.append(int(m.data)), qos)
        self.poses, self.episode = poses, episode
        self.task = str(poses["task"]) if "task" in poses.files else ""
        self.seed = int(poses["seed"])
        self.tripped = bool(poses["tripped"]) if "tripped" in poses.files else None
        self.result = json.loads(str(poses["result"])) if "result" in poses.files else None

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            self.rclpy.spin_once(self.node, timeout_sec=0.01)

    def status(self, state, **extra):
        d = {"state": state, "episode": self.episode, "seed": self.seed, "task": self.task, "tripped": self.tripped,
             "result": self.result, **extra}
        self.status_pub.publish(self.String(data=json.dumps(d)))

    def wait_for_recorder(self, timeout=180.0):
        topics = ["/camera/d405/color/image_raw", "/camera/d435/color/image_raw", "/replay/status"]
        end = time.time() + timeout
        print("REPLAY waiting for a recorder to subscribe to the camera topics and /replay/status", flush=True)
        while not all(self.node.count_subscribers(t) >= 1 for t in topics):
            self.spin(0.2)
            if time.time() > end:
                raise RuntimeError(f"no recorder subscribed within {timeout:.0f} s (needs {topics})")
        self.spin(2.0)                                           # let the subscriptions finish matching
        self.status("START", rows=int(len(self.poses["t"])))
        self.spin(0.5)

    def _stamp(self, t):
        sec = int(t)
        return int(sec), int((t - sec) * 1e9)

    def row(self, i, n, images, ack_timeout):
        t = float(self.poses["t"][i])
        sec, nsec = self._stamp(t)
        for name in ("d405", "d435"):
            img = images[name]
            m = self.Image()
            m.header.stamp.sec, m.header.stamp.nanosec, m.header.frame_id = sec, nsec, f"{name}_optical_frame"
            m.height, m.width, m.encoding, m.step = img.shape[0], img.shape[1], "rgb8", img.shape[1] * 3
            m.data = np.ascontiguousarray(img).tobytes()
            self.pubs[name].publish(m)
        j = self.JointState()
        j.header.stamp.sec, j.header.stamp.nanosec = sec, nsec
        f = np.atleast_1d(self.poses["fingers"][i])
        j.name = ARM + ["fr3_finger_joint1", "fr3_finger_joint2"]
        j.position = [float(x) for x in self.poses["q"][i]] + [float(f[0]), float(f[-1])]
        self.joint_pub.publish(j)
        self.status("ROW", row=i, rows=n, t=t)
        end = time.time() + ack_timeout
        while i not in self.acks:
            self.spin(0.01)
            if time.time() > end:
                raise RuntimeError(f"recorder did not acknowledge row {i} within {ack_timeout:.0f} s")
        self.acks.clear()

    def done(self, n):
        self.status("DONE", rows=n)
        self.spin(1.0)
        print("REPLAY published all rows", flush=True)
