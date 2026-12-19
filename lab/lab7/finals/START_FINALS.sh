#!/usr/bin/env bash
# One command for the finals: 3 arm stations + the mobile robot.
exec bash "$(dirname "$(readlink -f "$0")")/link/run_finals.sh" start "$@"
