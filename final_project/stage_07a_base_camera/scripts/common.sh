#!/usr/bin/env bash
stage7a_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-71}" IGN_PARTITION="${IGN_PARTITION:-lighting_stage7a}"
source "$stage7a_dir/../stage_06c_tracking_optimization/scripts/common.sh"
export PYTHONPATH="$stage7a_dir:$stage7a_dir/../stage_06d_final_presentation/media${PYTHONPATH:+:$PYTHONPATH}"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONNOUSERSITE=1
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>70</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>}"
