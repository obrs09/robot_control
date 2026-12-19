#!/usr/bin/env bash
stage7c_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-73}" IGN_PARTITION="${IGN_PARTITION:-lighting_stage7c}"
source "$stage7c_dir/../stage_07b_memory_orbit/scripts/common.sh"
export PYTHONPATH="$stage7c_dir${PYTHONPATH:+:$PYTHONPATH}"
