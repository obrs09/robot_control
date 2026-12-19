#!/usr/bin/env bash
stage6b_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source "$stage6b_dir/../stage_06_evaluation/scripts/common.sh"
export PYTHONPATH="$stage6b_dir${PYTHONPATH:+:$PYTHONPATH}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-63}"
export IGN_PARTITION="${IGN_PARTITION:-lighting_stage6b}"
