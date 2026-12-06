#!/usr/bin/env bash
# The twin as a service: headless stack + /twin/* interface (reset by service). scripts/serve.sh [seed]
exec "$(dirname "$0")/../run.sh" serve "$@"
