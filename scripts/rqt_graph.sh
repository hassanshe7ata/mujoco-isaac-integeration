#!/usr/bin/env bash
# Open the rqt_graph window on the RUNNING stack (start it first: scripts/stack.sh).
here="$(cd "$(dirname "$0")/.." && pwd)"
export DISPLAY="${DISPLAY:-:1}"
was_open=$(xhost 2>/dev/null | grep -c '^LOCAL:' || true)
xhost +local: > /dev/null
"$here/run.sh" fr3 ros2 run rqt_graph rqt_graph < /dev/null
[ "$was_open" != 0 ] || xhost -local: > /dev/null
