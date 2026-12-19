#!/usr/bin/env bash
stage8b_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-82}" IGN_PARTITION="${IGN_PARTITION:-lighting_stage8b}"
source "$stage8b_dir/../stage_08a_person_detection/scripts/common.sh"
export PYTHONPATH="$stage8b_dir${PYTHONPATH:+:$PYTHONPATH}"
