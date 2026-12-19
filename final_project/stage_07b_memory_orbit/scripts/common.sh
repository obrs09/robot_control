#!/usr/bin/env bash
stage7b_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-72}" IGN_PARTITION="${IGN_PARTITION:-lighting_stage7b}"
source "$stage7b_dir/../stage_07a_base_camera/scripts/common.sh"
export PYTHONPATH="$stage7b_dir${PYTHONPATH:+:$PYTHONPATH}"
