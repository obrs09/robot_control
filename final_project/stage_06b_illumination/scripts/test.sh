#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
out="${1:-$stage6b_dir/artifacts/tests/$(date +%Y%m%d-%H%M%S)}"
mkdir -p "$out"
/usr/bin/python3 -s -m unittest discover -s "$stage6b_dir/tests" -v 2>&1 | tee "$out/unit_tests.log"
status=0
/usr/bin/python3 -s -m lighting_illumination.headless_test --out "$out" 2>&1 | tee "$out/integration.log" || status=$?
if [ -f "$out/result.json" ]; then
  /usr/bin/python3 -s -m lighting_illumination.report --out "$out"
fi
exit "$status"
