#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
mkdir -p "$stage4_dir/artifacts/orbit"
/usr/bin/python3 -m unittest discover -s "$stage4_dir/tests/orbit" -p 'test_*.py' -v 2>&1 | tee "$stage4_dir/artifacts/orbit/unit_tests.log"
/usr/bin/python3 "$stage4_dir/tests/orbit/acceptance.py" 2>&1 | tee "$stage4_dir/artifacts/orbit/acceptance.log"
