#!/usr/bin/env bash
# MuJoCo headless + CRISP + RViz.   scripts/stack.sh [seed]           drag the hand in RViz
#                                    scripts/stack.sh [seed] --task    scripted peg-in-hole first, then drag
exec "$(dirname "$0")/../run.sh" stack "$@"
