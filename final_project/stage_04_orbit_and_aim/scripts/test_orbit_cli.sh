#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
exec /usr/bin/python3 "$stage4_dir/tests/orbit/cli_acceptance.py" "$@"
