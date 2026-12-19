#!/usr/bin/env bash
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/common.sh"
mkdir -p "$stage6_dir/artifacts"
/usr/bin/python3 -s -m unittest discover -s "$stage6_dir/tests" -v 2>&1 | tee "$stage6_dir/artifacts/unit_tests.log"
