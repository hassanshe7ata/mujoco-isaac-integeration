"""Snapshot of the running ROS graph: rqt_graph pictures, every topic's publishers, subscribers and QoS, node and
interface listings, and each key topic's rate and age. Runs inside the stack container (scripts/ros_report.sh).
"""
import json
import os
import subprocess
import time
from pathlib import Path

import numpy as np
import rclpy
from qt_dotgraph.pydotfactory import PydotFactory
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from rqt_graph.dotcode import NODE_TOPIC_ALL_GRAPH, NODE_NODE_GRAPH, RosGraphDotcodeGenerator
from rqt_graph.rosgraph2_impl import Graph

OUT = Path(os.environ.get("ROS_REPORT_OUT", "/home/ros/data/ros_report"))
NOISE = ("introspection_data", "transition_event", "parameter_events", "rosout", "/diagnostics", "controller_manager/activity")
HELPERS = ("peg_ros_report", "_ros2cli", "launch_ros", "rqt_gui")
MEASURE = os.environ.get("ROS_REPORT_MEASURE", "").split() or ["/target_pose", "/target_pose_safe", "/franka/joint_states", "/current_pose", "/franka_gripper/joint_states", "/tf",
           "/safety_gate/status", "/mj/body_tf"]
INTERFACES = ["geometry_msgs/msg/PoseStamped", "sensor_msgs/msg/JointState", "tf2_msgs/msg/TFMessage", "std_msgs/msg/String",
              "std_msgs/msg/Float64MultiArray", "geometry_msgs/msg/WrenchStamped", "franka_msgs/action/Grasp", "franka_msgs/action/Move"]


def sh(*cmd):
    return subprocess.run(cmd, capture_output=True, text=True, timeout=60).stdout.rstrip()


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node("peg_ros_report")
    graph = Graph(node)
    for _ in range(80):
        rclpy.spin_once(node, timeout_sec=0.05)
    graph.set_node_stale(5.0)
    graph.update()
    for _ in range(40):
        rclpy.spin_once(node, timeout_sec=0.05)
    graph.update()

    keep = lambda t: not any(s in t for s in NOISE)
    types = {t: v[0] for t, v in node.get_topic_names_and_types() if keep(t)}

    def ends(infos):
        out = {}
        for i in infos:
            if not any(h in i.node_name for h in HELPERS):
                q = i.qos_profile
                out[i.node_name] = f"{q.reliability.name.lower()}, {q.durability.name.lower()}"
        return out

    topics = {t: {"type": ty, "pub": ends(node.get_publishers_info_by_topic(t)),
                  "sub": ends(node.get_subscriptions_info_by_topic(t))} for t, ty in sorted(types.items())}
    nodes = sorted(n for n in node.get_node_names() if not any(h in n for h in HELPERS))

    # rqt_graph's own generator, so the pictures are what rqt_graph draws
    generator = RosGraphDotcodeGenerator(node)
    for name, mode in (("rqt_graph_nodes_topics", NODE_TOPIC_ALL_GRAPH), ("rqt_graph_nodes", NODE_NODE_GRAPH)):
        exclude = ",".join(f"-/.*{s.strip('/')}.*" for s in NOISE)
        dot = generator.generate_dotcode(
            rosgraphinst=graph, ns_filter="/,-.*peg_ros_report.*,-.*_ros2cli.*", topic_filter="/," + exclude,
            graph_mode=mode, dotcode_factory=PydotFactory(), hide_dead_end_topics=not os.environ.get("ROS_REPORT_DEAD_ENDS"), orientation="LR", rankdir="LR",
            accumulate_actions=True, quiet=True, hide_tf_nodes=False)
        (OUT / f"{name}.dot").write_text(dot)
        subprocess.run(["dot", "-Tpng", "-Gdpi=90", str(OUT / f"{name}.dot"), "-o", str(OUT / f"{name}.png")], check=True)

    measured = {}
    for t in MEASURE:                                   # one at a time: a Python probe cannot keep up with all at once
        if t not in types:
            continue
        rows = []

        def cb(m, rows=rows):
            header = getattr(m, "header", None) or (m.transforms[0].header if getattr(m, "transforms", None) else None)
            now = node.get_clock().now().nanoseconds * 1e-9
            rows.append((now, now - header.stamp.sec - header.stamp.nanosec * 1e-9 if header else np.nan))

        sub = node.create_subscription(get_message(types[t]), t, cb, QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT))
        end = time.time() + 6
        while time.time() < end:
            rclpy.spin_once(node, timeout_sec=0.001)
        node.destroy_subscription(sub)
        if len(rows) > 2:
            a = np.array(rows)
            measured[t] = {"hz": round((len(a) - 1) / (a[-1, 0] - a[0, 0]), 1),
                           "age_ms_median": None if np.isnan(a[:, 1]).all() else round(float(np.median(a[:, 1])) * 1000, 1),
                           "age_ms_p95": None if np.isnan(a[:, 1]).all() else round(float(np.percentile(a[:, 1], 95)) * 1000, 1)}

    (OUT / "graph.json").write_text(json.dumps({"nodes": nodes, "topics": topics, "measured": measured}, indent=2))
    (OUT / "node_info.txt").write_text("\n\n".join(sh("ros2", "node", "info", f"/{n}") for n in nodes))
    (OUT / "interfaces.txt").write_text("\n\n".join(f"$ ros2 interface show {i}\n{sh('ros2', 'interface', 'show', i)}" for i in INTERFACES))
    (OUT / "actions.txt").write_text(sh("ros2", "action", "list", "-t"))
    print("ROS_REPORT_OK", len(nodes), "nodes", len(topics), "topics", json.dumps(measured), flush=True)


if __name__ == "__main__":
    main()
