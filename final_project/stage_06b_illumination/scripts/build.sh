#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
bash "$stage6b_dir/../stage_06_evaluation/scripts/build.sh"
/usr/bin/python3 -s -m compileall -q "$stage6b_dir/lighting_illumination"
