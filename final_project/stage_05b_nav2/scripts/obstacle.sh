#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
export IGN_PARTITION="${IGN_PARTITION:-lighting_stage5b}"
case "${1:-status}" in
  place) model=orbit_obstacle; position='x: 1 y: -1.4 z: 0.325' ;;
  clear) model=orbit_obstacle; position='x: 8 y: 8 z: 0.325' ;;
  block) model=blocking_wall; position='x: 1.4 y: -1.4 z: 0.4' ;;
  unblock) model=blocking_wall; position='x: 8 y: 8 z: 0.4' ;;
  *) echo 'Usage: obstacle.sh place|clear|block|unblock'; exit 2 ;;
esac
ign service -s /world/stage5b/set_pose --reqtype ignition.msgs.Pose \
  --reptype ignition.msgs.Boolean --timeout 4000 \
  --req "name: \"$model\" position: {$position} orientation: {w: 1}"
