#!/usr/bin/env bash
# Offline checks of the model, the table area, the parts and the physics (under a minute).
exec "$(dirname "$0")/../run.sh" test "$@"
