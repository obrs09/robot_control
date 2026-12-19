#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
exec bash "$stage4_dir/scripts/run_keyboard.sh" "$@"
