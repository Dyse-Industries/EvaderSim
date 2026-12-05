#!/usr/bin/env bash
# Thin sidecar: poll for newly closed bags and run analysis/run.sh.
# Off unless Compose profile "analysis" is started. Idle is a sleep loop only.
set -euo pipefail

ROOT="${RESULTS_ROOT:-/sim/results}"
INTERVAL="${ANALYSIS_POLL_S:-15}"
STATE_DIR="${ANALYSIS_STATE_DIR:-/sim/results/.analysis_watch}"
mkdir -p "$STATE_DIR"

echo "analysis-watch: polling $ROOT every ${INTERVAL}s"

seen_key() {
  # Stable id for a closed bag directory.
  printf '%s' "$1" | tr '/' '_'
}

while true; do
  if [ "${EVADER_SKIP_ANALYSIS:-0}" = "1" ] || [ "${EVADER_SKIP_ANALYSIS:-}" = "true" ]; then
    sleep "$INTERVAL"
    continue
  fi
  # Every …/companion/<stamp>_*/metadata.yaml under results/
  while IFS= read -r -d '' meta; do
    bag_dir=$(dirname "$meta")
    companion=$(dirname "$bag_dir")
    run_dir=$(dirname "$companion")
    case_name=$(basename "$run_dir")
    test_name=$(basename "$(dirname "$run_dir")")
    key=$(seen_key "$bag_dir")
    marker="$STATE_DIR/$key"
    if [ -f "$marker" ]; then
      continue
    fi
    stem=$(basename "$bag_dir")
    # Stamp is YYYY-MM-DD_HH-MM-SS before the bag label.
    stamp=$(printf '%s\n' "$stem" | sed -n 's/^\([0-9][0-9][0-9][0-9]-[0-9][0-9]-[0-9][0-9]_[0-9][0-9]-[0-9][0-9]-[0-9][0-9]\).*/\1/p')
    echo "analysis-watch: closed bag $bag_dir"
    if TEST="$test_name" CASE="$case_name" STAMP="$stamp" RUN="$run_dir" \
      /sim/analysis/run.sh; then
      touch "$marker"
    else
      echo "analysis-watch: run.sh failed for $bag_dir (will retry)" >&2
    fi
  done < <(find "$ROOT" -type f -path '*/companion/*/metadata.yaml' -print0 2>/dev/null || true)
  sleep "$INTERVAL"
done
