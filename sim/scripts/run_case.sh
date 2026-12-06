#!/bin/bash
set -euo pipefail

case_name=${1:-${TEST:-}}
if [ -z "$case_name" ]; then
  echo "missing test case (smoke|track)" >&2
  exit 2
fi
if [ "$case_name" != "smoke" ] && [ "$case_name" != "track" ]; then
  echo "unknown test case $case_name (expected smoke or track)" >&2
  exit 2
fi

export TEST="$case_name"
python3 -m evadersim_py.smoke_track_runner
