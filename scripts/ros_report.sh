#!/usr/bin/env bash
# Snapshot the RUNNING ROS graph into output/ros_report/ (rqt_graph pictures, topics, node info, interfaces, rates).
set -e
here="$(cd "$(dirname "$0")/.." && pwd)"
"$here/run.sh" fr3 run mujoco peg_ros_report.py < /dev/null
mkdir -p "$here/output/ros_report"
cp "$here"/build/stack/data/ros_report/* "$here/output/ros_report/"
echo "written to output/ros_report/"
