#!/usr/bin/env bash
# The hand of the running stack.   scripts/gripper.sh open | close | grasp | status | move 0.04
# grasp = close with force. ASU's tool calls anything under 7 cm "closed", so lower that limit: the hand also opens to 6 cm.
[ "${1:-}" = grasp ] && set -- close --open-above 0.04
exec "$(dirname "$0")/../run.sh" fr3 gripper mujoco "$@"
