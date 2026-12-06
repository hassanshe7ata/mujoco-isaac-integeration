#!/usr/bin/env bash
# One mode: MuJoCo + CRISP headless (the ASU-FR3 stack) with RViz for control, and the Isaac Sim window replicating.
#   ./run.sh setup                  once: fetch ASU-FR3 at the pinned commit into build/asu
#   ./run.sh stack [seed] [--task] [--mujoco-window]
#                                   MuJoCo headless + CRISP + RViz; drag the hand in RViz. --task runs the scripted
#                                   peg-in-hole first. --mujoco-window: drag in a MuJoCo window instead of RViz.
#   ./run.sh isaac [--no-wrist] [--view overview|closeup]
#                                   the Isaac Sim window replicating the stack (either command may start first)
#   ./run.sh serve [seed]           the twin as a service: headless stack + /twin/reset, /twin/status, /twin/episode_result, /twin/health
#   ./run.sh record-states OUT.npz SECONDS   reference stage-1 recorder (twin/record_states.py)
#   ./run.sh replay EPISODE.npz [OUTDIR]     stage 2: recorded states -> RGB pictures of both cameras (no physics)
#   ./run.sh cameras                         headless live cameras from the running twin (/camera/d405, /camera/d435), for closed-loop tests
#   ./run.sh conform [seconds]      check the running twin against contract/twin_contract.yaml
#   ./run.sh up [seed]              headless stack only (used by the agent)
#   ./run.sh down                   stop the stack
#   ./run.sh test                   offline MuJoCo tests of the model, table area, parts and physics
#   ./run.sh fr3 <args>             any ASU ./fr3 command on the staged stack
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IMAGE="${MJ_IMAGE:-asu-fr3:0.1.0-dev}"
ISAAC_HOME="${ISAAC_HOME:-$HOME/isaacsim}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-89}"
STACK="$HERE/build/stack"

mj() {  # run a command in the stack image as the current user, on this project folder
  docker run --rm ${MJ_NAME:+--name "$MJ_NAME"} --network host --ipc host --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all -e MUJOCO_GL=egl \
    --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 -e ROS_DOMAIN_ID \
    -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp -e ROS_NETWORK_INTERFACE=lo -e CYCLONEDDS_URI=file:///p/config/cyclone_lo.xml \
    -v "$HERE:/p" -w /p --entrypoint bash "$IMAGE" -c "$1"
}

fr3() {  # the ASU launcher, on the staged copy of the repository
  (cd "$STACK" && FR3_PROJECT=peg-lab FR3_SCENE=scene_peg_v9f.xml CYCLONE_CONFIG=cyclone_isaac.xml ROS_NETWORK_INTERFACE=lo ./fr3 "$@")
}

isaac_python() {
  env -u PYTHONPATH -u AMENT_PREFIX_PATH -u CMAKE_PREFIX_PATH OMNI_KIT_ACCEPT_EULA="${OMNI_KIT_ACCEPT_EULA:-YES}" \
    DISPLAY="${DISPLAY:-:1}" ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_NETWORK_INTERFACE=lo \
    CYCLONEDDS_URI="file://$HERE/config/cyclone_lo.xml" PYTHONDONTWRITEBYTECODE=1 \
    LD_LIBRARY_PATH="$ISAAC_HOME/venv/lib/python3.12/site-packages/isaacsim/exts/isaacsim.ros2.core/jazzy/lib" \
    "$ISAAC_HOME/venv/bin/python" "$@"
}

need_setup() { [ -d "$HERE/build/asu/models" ] || { echo "run ./run.sh setup first"; exit 1; }; }

up() {  # up SEED [--rviz]
  local seed="$1"; shift
  need_setup; down
  mj "python3 crisp/stage.py --seed $seed"
  mkdir -p "$HERE/output"
  fr3 up mujoco "$@" > "$HERE/output/stack_seed_$seed.log" 2>&1 < /dev/null &
  echo $! > "$HERE/output/stack.pid"
  for _ in $(seq 120); do
    grep -q "hand: fingers simulated" "$HERE/output/stack_seed_$seed.log" 2>/dev/null &&
      fr3 ctl mujoco 2>/dev/null < /dev/null | grep -q "cartesian_impedance_controller" && { sleep 5; echo "stack up (seed $seed)"; return 0; }
    sleep 2
  done
  echo "the stack did not come up, see output/stack_seed_$seed.log"; tail -20 "$HERE/output/stack_seed_$seed.log"; return 1
}

down() { [ -x "$STACK/fr3" ] && fr3 down mujoco > /dev/null 2>&1 < /dev/null || true; }

BRIDGE=peg-lab-bridge
stop_bridge() { docker stop -t 2 "$BRIDGE" > /dev/null 2>&1 || true; }

isaac_window() {
  local log="$HERE/output/isaac_window.log" blog="$HERE/output/bridge.log" pid status=0
  need_setup; mkdir -p "$HERE/output/live"; rm -f "$HERE/output/live/stop"
  [ -f "$STACK/scripts/peg_scene.json" ] || mj "python3 crisp/stage.py --seed 0"
  stop_bridge
  mj "python3 crisp/bridge.py --export-only"
  trap 'touch "$HERE/output/live/stop"; stop_bridge' EXIT
  trap 'exit 130' INT TERM
  isaac_python "$HERE/isaac/live_view.py" "$@" > "$log" 2>&1 < /dev/null &
  pid=$!
  MJ_NAME="$BRIDGE" mj "source /opt/ros/jazzy/setup.bash && exec python3 -u crisp/bridge.py" > "$blog" 2>&1 < /dev/null &
  echo "opening the Isaac Sim window (log: output/isaac_window.log); do not press Play. Close it to stop."
  tile "Isaac Sim Python" left &
  wait "$pid" || true
  grep -E "^LIVE" "$log" || true
  grep -qE "^LIVE_(OK|NOTHING_RECEIVED)" "$log" || { grep "py stderr" "$log" | tail -15 || true; echo "Isaac failed (a startup crash? run again), see $log"; status=1; }
  return $status
}

tile() {  # tile TITLE left|right: put a window on one half of the screen once it appears (needs wmctrl)
  command -v wmctrl > /dev/null || return 0
  export DISPLAY="${DISPLAY:-:1}"
  for _ in $(seq 90); do wmctrl -l | grep -q "$1" && break; sleep 2; done
  sleep 3
  local w h x=0; read -r w h <<< "$(xdpyinfo | awk '/dimensions/{split($2, d, "x"); print d[1], d[2]}')"
  [ "$2" = right ] && x=$((w / 2))
  wmctrl -r "$1" -b remove,maximized_vert,maximized_horz 2>/dev/null || true
  wmctrl -r "$1" -e "0,$x,40,$((w / 2 - 8)),$((h - 80))" 2>/dev/null || true
}

start_control() {  # start_control SCRIPT LOG: ASU's RViz marker script or our MuJoCo window, inside the stack
  (cd "$STACK" && FR3_PROJECT=peg-lab FR3_SCENE=scene_peg_v9f.xml CYCLONE_CONFIG=cyclone_isaac.xml ROS_NETWORK_INTERFACE=lo \
    exec ./fr3 run mujoco "$1") > "$2" 2>&1 < /dev/null &
}

gate_passes() {
  local state
  state="$(fr3 gate mujoco status 2>/dev/null < /dev/null | head -1)" || return 1
  [[ "$state" == \{* && "$state" != *'"state": "TRIPPED"'* ]]
}

stack() {
  local seed=0 task=0 control=rviz status=0
  for a in "$@"; do
    case "$a" in
      --task) task=1 ;;
      --mujoco-window) control=mujoco ;;
      *) [[ "$a" =~ ^[0-9]+$ ]] || { echo "usage: ./run.sh stack [seed] [--task] [--mujoco-window]"; return 1; }; seed="$a" ;;
    esac
  done
  export DISPLAY="${DISPLAY:-:1}"
  # ASU's ./fr3 up --rviz lets local programs use your display (xhost +local:); put it back afterwards if it was off
  [ "$(xhost 2>/dev/null | grep -c '^LOCAL:' || true)" != 0 ] || RESTORE_X=1
  trap 'down; [ -z "${RESTORE_X:-}" ] || xhost -local: > /dev/null 2>&1 || true' EXIT
  trap 'exit 130' INT TERM
  up "$seed" --rviz
  tile asu_fr3.rviz right &
  if [ "$task" = 1 ]; then
    echo "running the scripted peg-in-hole (output/task.log)"
    timeout 400 bash -c "cd '$STACK' && FR3_PROJECT=peg-lab FR3_SCENE=scene_peg_v9f.xml CYCLONE_CONFIG=cyclone_isaac.xml ROS_NETWORK_INTERFACE=lo ./fr3 run mujoco peg_task.py" \
      > "$HERE/output/task.log" 2>&1 < /dev/null || true
    grep -E "^TASK_" "$HERE/output/task.log" || { tail -15 "$HERE/output/task.log"; status=1; }
  fi
  local script=09_rviz_goal.py log="$HERE/output/manual_control.log" pid
  [ "$control" = mujoco ] && script=peg_viewer.py
  start_control "$script" "$log"; pid=$!
  [ "$control" = mujoco ] && tile MuJoCo right &
  echo
  if [ "$control" = rviz ]; then
    echo "MANUAL CONTROL: in RViz drag the arrows / square / ring around the green ball."
  else
    echo "MANUAL CONTROL: in the MuJoCo window Ctrl + right-drag moves, Ctrl + left-drag turns, ',' grasps, '.' opens."
  fi
  echo "  Isaac window (other terminal): scripts/isaac.sh      Gripper: scripts/gripper.sh grasp | open"
  echo "  Stop: Ctrl-C here, or scripts/stop.sh                New layout: stop, then start with another seed"
  while true; do
    if kill -0 "$pid" 2>/dev/null; then sleep 2; continue; fi
    # a safety gate trip ends ASU's target scripts: keep the session, wait for the reset, then start control again
    if grep -q "safety gate is TRIPPED\|safety gate TRIPPED" "$log"; then
      echo; grep -o "external load[^)]*)\|safety gate is TRIPPED ([^)]*)" "$log" | tail -1
      echo "SAFETY GATE TRIPPED: the arm holds. Run scripts/reset_gate.sh in another terminal to continue."
      until gate_passes; do fr3 ctl mujoco > /dev/null 2>&1 < /dev/null || return $status; sleep 3; done
      start_control "$script" "$log"; pid=$!
      echo "gate reset: manual control is back"
    else
      echo "control ended:"; tail -5 "$log"
      grep -q Traceback "$log" && status=1
      return $status
    fi
  done
}

cmd="${1:-help}"; shift || true
case "$cmd" in
  setup)
    url="$(awk '/asu_repo:/{print $2}' "$HERE/config/scene.yaml")"; rev="$(awk '/asu_commit:/{print $2}' "$HERE/config/scene.yaml")"
    [ -d "$HERE/build/asu/.git" ] || git clone -q "$url" "$HERE/build/asu"
    git -C "$HERE/build/asu" fetch -q origin; git -C "$HERE/build/asu" checkout -q "$rev"
    docker image inspect "$IMAGE" > /dev/null || { echo "image $IMAGE missing: (cd build/asu && ./fr3 build)"; exit 1; }
    echo "ASU-FR3 at $(git -C "$HERE/build/asu" log -1 --format='%h %s')"
    mj "python3 crisp/stage.py --seed 0"
    (cd "$STACK" && FR3_SCENE=scene_peg_v9f.xml FR3_CUSTOM_HAND=1 FR3_TCP_XYZ="-0.00135 0 0.12012" ./fr3 urdf > /dev/null 2>&1)
    grep -q fr3_d405_optical_frame "$STACK/data/urdf/fr3.urdf" || { echo "the exported URDF does not have the fin-ray hand"; exit 1; }
    echo "controller URDF exported: build/stack/data/urdf/fr3.urdf" ;;
  stack) stack "$@" ;;
  isaac) isaac_window "$@" ;;
  record-states) mj "source /opt/ros/jazzy/setup.bash && python3 -u twin/record_states.py $*" ;;      # OUT.npz SECONDS (paths under /p)
  replay)  # replay EPISODE.npz [OUTDIR] [--publish] [--max-frames N] [--quality path]: stage 2, states -> RGB (pictures, or ROS topics with --publish), no physics
    src="$(realpath "$1")"; shift; out="$HERE/output/replay/$(basename "$src" .npz)"
    [[ "${1:-}" == --* || -z "${1:-}" ]] || { out="$(realpath -m "$1")"; shift; }
    [[ "$out" == "$HERE"/* ]] || { echo "output must be inside $HERE"; exit 1; }
    rel() { echo "/p/${1#$HERE/}"; }
    need_setup; mkdir -p "$out" "$HERE/output"; cp "$src" "$out/episode.npz"      # the container only sees this project
    mj "python3 crisp/replay_poses.py $(rel "$out")/episode.npz $(rel "$out")/poses.npz" || exit 1
    mj "python3 crisp/bridge.py --export-only"
    isaac_python "$HERE/isaac/replay_render.py" "$out/poses.npz" "$out" "$@" 2>&1 | grep -E "^(RENDER|REPLAY|Traceback|AssertionError|.*Error)" ;;
  cameras)  # headless Isaac live cameras: /camera/d405/... and /camera/d435/... from the running twin (closed-loop tests; not with replay)
    need_setup; mkdir -p "$HERE/output/live"; rm -f "$HERE/output/live/stop"
    [ -f "$STACK/scripts/peg_scene.json" ] || mj "python3 crisp/stage.py --seed 0"
    stop_bridge; mj "python3 crisp/bridge.py --export-only"
    trap 'touch "$HERE/output/live/stop"; stop_bridge' EXIT
    trap 'exit 130' INT TERM
    MJ_NAME="$BRIDGE" mj "source /opt/ros/jazzy/setup.bash && exec python3 -u crisp/bridge.py" > "$HERE/output/bridge.log" 2>&1 < /dev/null &
    echo "headless live cameras (log: output/live_cameras.log); Ctrl-C stops"
    isaac_python "$HERE/isaac/live_cameras.py" "$@" > "$HERE/output/live_cameras.log" 2>&1 < /dev/null ;;
  conform) mj "source /opt/ros/jazzy/setup.bash && python3 -u twin/conformance.py $*" ;;
  smoke) mj "source /opt/ros/jazzy/setup.bash && python3 -u twin/smoke_test.py $*" ;;
  up) up "${1:-0}" ;;
  serve)  # the twin as a service: stack headless + /twin/* interface; reset by /twin/reset (twin/twin_node.py)
    seed="${1:-0}"; need_setup; mkdir -p "$HERE/output/twin"; rm -f "$HERE/output/twin/"*.json
    docker stop -t 2 peg-lab-twin > /dev/null 2>&1 || true
    trap 'docker stop -t 2 peg-lab-twin > /dev/null 2>&1 || true; down' EXIT
    trap 'exit 130' INT TERM
    MJ_NAME=peg-lab-twin mj "source /opt/ros/jazzy/setup.bash && exec python3 -u twin/twin_node.py" > "$HERE/output/twin_node.log" 2>&1 < /dev/null &
    python3 "$HERE/twin/agent.py" --seed "$seed" ;;
  down) down; echo "stack stopped" ;;
  test) need_setup; mj "python3 -m pytest -q -p no:cacheprovider tests $*" ;;
  fr3) fr3 "$@" ;;
  *) sed -n '2,11p' "$0"; exit 1 ;;
esac
