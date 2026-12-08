#!/bin/bash
set -euo pipefail
# Compatibility wrapper: prefer `evadersim validate all`.
cd "$(dirname "$0")/.."
./scripts/run_set.sh smoke
exec ./scripts/run_set.sh track
