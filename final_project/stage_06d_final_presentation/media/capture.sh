#!/usr/bin/env bash
set -eo pipefail
media_dir=$(cd -- "$(dirname -- "$0")" && pwd)
source "$media_dir/../../stage_06c_tracking_optimization/scripts/common.sh"
export PYTHONNOUSERSITE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 ROS_LOCALHOST_ONLY=1
for stage in "$@"; do
  /usr/bin/python3 -s "$media_dir/capture.py" "$stage"
done
