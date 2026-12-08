#!/usr/bin/env bash
# Wrapper around prune_bags.py (dry-run unless --yes).
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
export PYTHONPATH="${ROOT}/evader-py/src${PYTHONPATH:+:$PYTHONPATH}"
exec python3 "${ROOT}/sim/analysis/prune_bags.py" "$@"
