#!/usr/bin/env bash
# Show the safety gate's state, then clear a trip (do this after removing the cause).
run="$(dirname "$0")/../run.sh"
"$run" fr3 gate mujoco status
exec "$run" fr3 gate mujoco reset
