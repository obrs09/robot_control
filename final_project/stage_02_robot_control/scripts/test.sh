#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
# Humble apt packages use Ubuntu's Python 3.10, even when Conda is active.
/usr/bin/python3 "$stage2_dir/tests/acceptance.py" 2>&1 | tee "$stage2_dir/artifacts/acceptance.log"
