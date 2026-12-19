#!/usr/bin/env bash
stage8a_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-81}" IGN_PARTITION="${IGN_PARTITION:-lighting_stage8a}"
source "$stage8a_dir/../stage_07c_dual_gimbal/scripts/common.sh"
export PYTHONPATH="$stage8a_dir${PYTHONPATH:+:$PYTHONPATH}"
