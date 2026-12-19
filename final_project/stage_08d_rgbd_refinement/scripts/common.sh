#!/usr/bin/env bash
stage8d_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-84}" IGN_PARTITION="${IGN_PARTITION:-lighting_stage8d}"
source "$stage8d_dir/../stage_08c_person_follow/scripts/common.sh"
export PYTHONPATH="$stage8d_dir${PYTHONPATH:+:$PYTHONPATH}"
