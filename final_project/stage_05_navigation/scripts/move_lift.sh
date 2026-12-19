#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
exec ros2 run lighting_mast_manager manual_joints --keep-aim "$@"
