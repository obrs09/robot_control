#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
exec /usr/bin/python3 "$stage5_dir/tools/obstacle.py" "$@"
