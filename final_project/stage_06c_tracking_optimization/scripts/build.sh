#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
bash "$stage6c_dir/../stage_06b_illumination/scripts/build.sh"
/usr/bin/python3 -s -m compileall -q "$stage6c_dir/lighting_tracking_optimization"
