#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
mkdir -p "$stage4_dir/artifacts"
/usr/bin/python3 -m unittest discover -s "$stage4_dir/tests" -p 'test_*.py' -v 2>&1 | tee "$stage4_dir/artifacts/unit_tests.log"
/usr/bin/python3 "$stage4_dir/tests/acceptance.py" 2>&1 | tee "$stage4_dir/artifacts/acceptance.log"

