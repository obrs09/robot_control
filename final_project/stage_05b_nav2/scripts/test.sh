#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
/usr/bin/python3 -m unittest discover -s "$stage5b_dir/tests" -p 'test_*.py' -v 2>&1 | tee "$stage5b_dir/artifacts/unit_tests.log"
/usr/bin/python3 "$stage5b_dir/tests/acceptance.py" 2>&1 | tee "$stage5b_dir/artifacts/acceptance.log"
