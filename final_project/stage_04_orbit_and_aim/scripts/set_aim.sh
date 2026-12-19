#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
case "${1:-}" in
  on) enabled=true ;;
  off) enabled=false ;;
  *) echo "Usage: bash scripts/set_aim.sh on|off"; exit 2 ;;
esac
exec ros2 service call /aim/set_enabled std_srvs/srv/SetBool "{data: $enabled}"

