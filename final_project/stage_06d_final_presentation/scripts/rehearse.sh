#!/usr/bin/env bash
# Three fresh, isolated simulations; no Gazebo/RViz viewer is launched.
set -eo pipefail
stage6d_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
source "$stage6d_dir/../stage_06c_tracking_optimization/scripts/common.sh"
out="${1:-$stage6d_dir/artifacts/rehearsal-$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$out"
if [ -e "$out/summary.json" ]; then
  echo 'Choose a new output directory; rehearsal evidence is never overwritten.' >&2
  exit 2
fi
status=0
for scenario in static_lift orbit_lift safety; do
  trial="$out/$scenario"
  mkdir -p "$trial"
  /usr/bin/python3 -s -m lighting_tracking_optimization.evaluation \
    --out "$trial" --mode optimized --scenario "$scenario" --repeat 1 --domain 166 \
    2>&1 | tee "$trial/console.log" || status=1
done
/usr/bin/python3 -s "$stage6d_dir/tools/summarize_rehearsal.py" "$out" || status=1
exit "$status"
