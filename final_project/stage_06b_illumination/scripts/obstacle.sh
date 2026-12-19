#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
exec bash "$stage6b_dir/../stage_05b_nav2/scripts/obstacle.sh" "$@"
