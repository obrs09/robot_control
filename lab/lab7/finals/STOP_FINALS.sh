#!/usr/bin/env bash
exec bash "$(dirname "$(readlink -f "$0")")/link/run_finals.sh" stop "$@"
