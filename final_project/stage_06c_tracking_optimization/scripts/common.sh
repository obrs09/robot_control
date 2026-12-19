#!/usr/bin/env bash
stage6c_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-64}"
export IGN_PARTITION="${IGN_PARTITION:-lighting_stage6c}"
source "$stage6c_dir/../stage_06b_illumination/scripts/common.sh"
export PYTHONPATH="$stage6c_dir${PYTHONPATH:+:$PYTHONPATH}"
