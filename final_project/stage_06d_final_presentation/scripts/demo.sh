#!/usr/bin/env bash
# Convenience entry point only: algorithms and normal session ownership remain in 6C.
set -eo pipefail
stage6d_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
command="${1:-help}"
if [ "$#" -gt 0 ]; then shift; fi
case "$command" in
  start|status|stop|point|mast|orbit|navigation|obstacle)
    exec bash "$stage6d_dir/../stage_06c_tracking_optimization/scripts/$command.sh" "$@" ;;
  *) printf '%s\n' 'Usage: bash scripts/demo.sh {start|status|stop|point|mast|orbit|navigation|obstacle} [arguments]' 
     [ "$command" = help ] || exit 2 ;;
esac
