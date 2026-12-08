#!/bin/bash
# Compatibility wrapper: prefer `evadersim validate <smoke|track>`.
# One procedure, one fresh stack. Pose/world/RC come from the environment (ROVER_*).
cd "$(dirname "$0")/.."
export USERNAME="${USERNAME:-$(id -un)}"
export USER_UID="${USER_UID:-$(id -u)}"
export USER_GID="${USER_GID:-$(id -g)}"
if [ -z "$RUN_SET_AWAKE" ] && command -v caffeinate >/dev/null; then
  export RUN_SET_AWAKE=1; exec caffeinate -i "$0" "$@"
fi
procedure=${1:?usage: ./scripts/run_set.sh smoke|track}
export PYTHONPATH="${PWD}/evadersim-py/src${PYTHONPATH:+:$PYTHONPATH}"
export EVADERSIM_PROCEDURE="$procedure"
exec python3 - <<'PY'
import os
from pathlib import Path
from evadersim_py.runtime import run_test

raise SystemExit(run_test(Path(".").resolve(), os.environ["EVADERSIM_PROCEDURE"]))
PY
