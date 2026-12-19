#!/usr/bin/env bash
stage8e_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-85}" IGN_PARTITION="${IGN_PARTITION:-lighting_stage8e}"
source "$stage8e_dir/../stage_08d_rgbd_refinement/scripts/common.sh"
export PYTHONPATH="$stage8e_dir${PYTHONPATH:+:$PYTHONPATH}"
