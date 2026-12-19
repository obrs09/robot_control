#!/usr/bin/env bash
stage8c_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-83}" IGN_PARTITION="${IGN_PARTITION:-lighting_stage8c}"
source "$stage8c_dir/../stage_08b_person_rgbd/scripts/common.sh"
export PYTHONPATH="$stage8c_dir${PYTHONPATH:+:$PYTHONPATH}"
