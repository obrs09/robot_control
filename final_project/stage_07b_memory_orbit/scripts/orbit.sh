#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "$0")/common.sh"
case "${1:-}" in
  start|stop) exec ros2 service call "/orbit360/$1" std_srvs/srv/Trigger '{}' ;;
  *) echo 'Usage: bash scripts/orbit.sh start|stop' >&2; exit 2 ;;
esac
