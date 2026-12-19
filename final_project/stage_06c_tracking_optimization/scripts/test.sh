#!/usr/bin/env bash
set -eo pipefail
trap 'exit 130' INT TERM
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
out="${1:-$stage6c_dir/artifacts/validation-$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$out"
/usr/bin/python3 -s -m lighting_tracking_optimization.provenance --out "$out/environment.json"
/usr/bin/python3 -s -m unittest discover -s "$stage6c_dir/tests" -v 2>&1 | tee "$out/unit_tests.log"
status=0
# Alternate mode order between repeats to reduce simple host/order bias.
for repeat in 1 2; do
  if [ "$repeat" = 1 ]; then modes='baseline optimized'; else modes='optimized baseline'; fi
  for scenario in orbit_lift static_lift; do
    for mode in $modes; do
      trial="$out/${mode}_${scenario}_r${repeat}"
      mkdir -p "$trial"
      /usr/bin/python3 -s -m lighting_tracking_optimization.evaluation --out "$trial" \
        --mode "$mode" --scenario "$scenario" --repeat "$repeat" 2>&1 | tee "$trial/console.log" || status=1
    done
  done
done
trial="$out/optimized_safety"
mkdir -p "$trial"
/usr/bin/python3 -s -m lighting_tracking_optimization.evaluation --out "$trial" \
  --mode optimized --scenario safety --repeat 1 2>&1 | tee "$trial/console.log" || status=1
/usr/bin/python3 -s -m lighting_tracking_optimization.report --root "$out" || status=1
exit "$status"
