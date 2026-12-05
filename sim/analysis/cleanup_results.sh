#!/usr/bin/env bash
# Wrapper around cleanup_results.py (dry-run unless --yes).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
exec python "${ROOT}/sim/analysis/cleanup_results.py" "$@"
