#!/usr/bin/env bash
# Stop everything this project started: the Isaac window, the bridge and the CRISP stack.
here="$(cd "$(dirname "$0")/.." && pwd)"
mkdir -p "$here/output/live"; touch "$here/output/live/stop"
docker stop -t 2 peg-lab-bridge > /dev/null 2>&1 || true
"$here/run.sh" down
for _ in $(seq 20); do pgrep -f "$here/isaac/live_view.py" > /dev/null || break; sleep 1; done
pkill -f "$here/isaac/live_view.py" 2>/dev/null || true
echo "stopped"
