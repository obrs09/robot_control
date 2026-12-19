#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "$0")/common.sh"
exec bash "$stage7b_dir/scripts/orbit.sh" "$@"
