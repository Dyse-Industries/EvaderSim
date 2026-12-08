#!/bin/bash
# One procedure, one fresh stack. Pose, world, and an optional RC file come from the environment.
# Usage (from sim/), normally via ./evadersim test:
#   ./scripts/run_set.sh smoke
#   ./scripts/run_set.sh track
cd "$(dirname "$0")/.."
export USERNAME="${USERNAME:-$(id -un)}"
export USER_UID="${USER_UID:-$(id -u)}"
export USER_GID="${USER_GID:-$(id -g)}"
if [ -z "$RUN_SET_AWAKE" ] && command -v caffeinate >/dev/null; then
  export RUN_SET_AWAKE=1; exec caffeinate -i "$0" "$@"
fi
PROJECT="-p sim"
export TEST=${1:?usage: ./scripts/run_set.sh smoke|track}
if [ "$TEST" != "smoke" ] && [ "$TEST" != "track" ]; then
  echo "unknown procedure $TEST" >&2
  exit 2
fi
if [ -n "${RC_FILE:-}" ]; then
  if [ "$TEST" != "track" ]; then
    echo "$TEST does not drive; an RC file is only for track" >&2
    exit 2
  fi
fi
export WORLD_FILE="${WORLD_FILE:-/sim/assets/worlds/air_ground.sdf}"
export WORLD_NAME="${WORLD_NAME:-air_ground}"
export CAR_NORTH="${CAR_NORTH:-3}"
export CAR_EAST="${CAR_EAST:-0}"
export CAR_HEADING="${CAR_HEADING:-0}"
export BATTERY_LOW_FRACTION="${BATTERY_LOW_FRACTION:-1.0}"
# Browser sim auto-starts FollowCar. Smoke/track leave mission idle; track starts via service.
export MISSION="${MISSION:-none}"
export FOLLOW_DURATION_S="${FOLLOW_DURATION_S:-3600.0}"
rc_tag=""
if [ -n "${RC_FILE:-}" ]; then
  base=$(basename "$RC_FILE")
  rc_tag="__${base%.*}"
fi
export CASE="${CASE:-${WORLD_NAME}__n${CAR_NORTH}_e${CAR_EAST}_h${CAR_HEADING}${rc_tag}}"
export STAMP=$(date +%Y-%m-%d_%H-%M-%S)
mkdir -p "results/$TEST/$CASE/companion"
cat > results/.last_run <<EOF
TEST=${TEST}
CASE=${CASE}
STAMP=${STAMP}
EOF
# Record env/sw identity (git commit, world/SDF/parm hashes, image digests) for run manifests.
python3 - "$PWD/.." "results/$TEST/$CASE/env_manifest.json" "${WORLD_FILE}" <<'PY' || true
import json, subprocess, sys
from pathlib import Path
repo_root = Path(sys.argv[1]).resolve()
out_path = Path(sys.argv[2])
world_file = sys.argv[3]
sys.path.insert(0, str(repo_root / "evader-py"))
from evader_py.host.manifest import collect_env_sw
digests = {}
for img in ("evader:companion", "evader:test", "evader:analysis"):
    r = subprocess.run(["docker", "image", "inspect", "--format", "{{.Id}}", img], check=False, capture_output=True, text=True)
    if r.returncode == 0 and r.stdout.strip():
        digests[img] = r.stdout.strip()
out_path.write_text(json.dumps(collect_env_sw(repo_root, world_file=world_file, image_digests=digests), indent=2) + "\n")
PY
echo "=== $TEST  world $WORLD_NAME  car ${CAR_NORTH} N ${CAR_EAST} E heading ${CAR_HEADING} ==="
if [ -n "${COHORT_SHAPE:-}" ]; then
  echo "    cohort: shape=${COHORT_SHAPE} size_m=${COHORT_SIZE_M} speed_mps=${COHORT_SPEED_MPS} seed=${COHORT_SEED:-0} case=${CASE}"
fi
echo "    logs: sim/results/$TEST/$CASE/"
if [ "${EVADER_SKIP_BUILD:-0}" != "1" ] && [ "${EVADER_SKIP_BUILD:-}" != "true" ]; then
  docker compose $PROJECT --profile test build companion
  docker compose $PROJECT --profile test build test
fi
docker compose $PROJECT --profile test up --abort-on-container-exit --exit-code-from test \
  --attach test --quiet-pull 2>&1 | grep --line-buffered -v -E '^ *(Container|Network) |^\[\+\]|orphan containers'
status=${PIPESTATUS[0]}
docker compose $PROJECT --profile test down >/dev/null 2>&1
# Post-run analysis stub (does not override procedure exit unless STRICT).
if [ "${EVADER_SKIP_ANALYSIS:-0}" != "1" ] && [ "${EVADER_SKIP_ANALYSIS:-}" != "true" ]; then
  if ! docker image inspect evader:analysis >/dev/null 2>&1; then
    docker compose $PROJECT --profile summary build analysis >/dev/null
  fi
  set +e
  docker compose $PROJECT --profile summary run --rm --no-deps analysis
  analysis_status=$?
  set -e
  if [ "$analysis_status" -ne 0 ]; then
    echo "analysis: one-shot exited $analysis_status" >&2
    if [ "${EVADER_ANALYSIS_STRICT:-0}" = "1" ]; then
      exit "$analysis_status"
    fi
  fi
fi
exit "$status"
