#!/usr/bin/env bash
stage6_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source "$stage6_dir/../stage_05b_nav2/scripts/common.sh"
export PYTHONPATH="$stage6_dir${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONNOUSERSITE=1
export MPLBACKEND=Agg
export OPENBLAS_NUM_THREADS=1
export OMP_NUM_THREADS=1
