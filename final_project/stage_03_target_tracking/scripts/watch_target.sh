#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
exec ros2 topic echo /target/status lighting_tracking_interfaces/msg/TargetEstimate "$@"

