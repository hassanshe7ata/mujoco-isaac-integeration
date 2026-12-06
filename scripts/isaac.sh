#!/usr/bin/env bash
# The Isaac Sim window that replicates the running stack. Start it in a second terminal; close the window to stop.
exec "$(dirname "$0")/../run.sh" isaac "$@"
