#!/usr/bin/env bash
# Post-run analysis launch. The analysis Compose service starts this file.
# Runs P1 (analyze) on the closed bag, then P2 (pool) -> P3 (simulate) -> P4 (grade)
# across all valid replay folders under sim/results/analysis/.
# Env: TEST, CASE, STAMP, RUN. Optional: EVADER_SKIP_ANALYSIS=1, PARAMS, MC_DRAWS, MC_SEED.
set -euo pipefail

if [ "${EVADER_SKIP_ANALYSIS:-0}" = "1" ] || [ "${EVADER_SKIP_ANALYSIS:-}" = "true" ]; then
  echo "analysis: skipped (EVADER_SKIP_ANALYSIS)"
  exit 0
fi

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
SIM_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"

# Host checkout: sim/ sits next to evader-py/ and ros/.
# Analysis image: only sim/ is mounted at /sim; evader-py at /opt/evader-py.
if [ -d "$SIM_ROOT/../evader-py" ]; then
  REPO_ROOT="$(cd "$SIM_ROOT/.." && pwd)"
  RUN="${RUN:-${REPO_ROOT}/sim/results/${TEST:-sim}/${CASE:-session}}"
  ANALYSIS_ROOT="${ANALYSIS_ROOT:-${REPO_ROOT}/sim/results/analysis}"
  PARAMS="${PARAMS:-${REPO_ROOT}/ros/src/evader_companion/config/sim.yaml}"
  export PYTHONPATH="${REPO_ROOT}/evader-py${PYTHONPATH:+:$PYTHONPATH}"
else
  RUN="${RUN:-${SIM_ROOT}/results/${TEST:-sim}/${CASE:-session}}"
  ANALYSIS_ROOT="${ANALYSIS_ROOT:-${SIM_ROOT}/results/analysis}"
  PARAMS="${PARAMS:-/opt/sim.yaml}"
  export PYTHONPATH="/opt/evader-py${PYTHONPATH:+:$PYTHONPATH}"
fi

TEST="${TEST:-sim}"
CASE="${CASE:-session}"
STAMP="${STAMP:-}"
MC_DRAWS="${MC_DRAWS:-20}"
MC_SEED="${MC_SEED:-0}"
MC_JOBS="${MC_JOBS:-}"
PYTHON="${PYTHON:-/opt/venv/bin/python}"
if [ ! -x "$PYTHON" ]; then
  PYTHON=python3
fi

companion_dir="${RUN}/companion"
if [ ! -d "$companion_dir" ]; then
  echo "analysis: no companion dir at $companion_dir" >&2
  exit 0
fi

bag_dir=""
if [ -n "$STAMP" ]; then
  for d in "$companion_dir"/"${STAMP}"_*; do
    if [ -d "$d" ] && [ -f "$d/metadata.yaml" ]; then
      bag_dir=$d
      break
    fi
  done
fi
if [ -z "$bag_dir" ]; then
  newest=""
  newest_mtime=0
  for d in "$companion_dir"/*; do
    [ -d "$d" ] || continue
    [ -f "$d/metadata.yaml" ] || continue
    m=$(stat -c %Y "$d/metadata.yaml" 2>/dev/null || stat -f %m "$d/metadata.yaml")
    if [ "$m" -gt "$newest_mtime" ]; then
      newest_mtime=$m
      newest=$d
    fi
  done
  bag_dir=$newest
fi

if [ -z "$bag_dir" ]; then
  echo "analysis: no closed bag (metadata.yaml) under $companion_dir" >&2
  exit 0
fi

bag=""
# Prefer an already-decompressed .mcap; rosbag2 file compression leaves *.mcap.zstd.
for f in "$bag_dir"/*.mcap "$bag_dir"/*.mcap.zstd; do
  if [ -f "$f" ]; then
    bag=$f
    break
  fi
done
if [ -z "$bag" ]; then
  echo "analysis: no .mcap in $bag_dir" >&2
  exit 0
fi

truth=""
if [ -n "$STAMP" ] && [ -f "$RUN/truth_${STAMP}.jsonl" ]; then
  truth="$RUN/truth_${STAMP}.jsonl"
elif [ -L "$RUN/truth.jsonl" ] || [ -f "$RUN/truth.jsonl" ]; then
  truth="$RUN/truth.jsonl"
fi

if [ -z "$truth" ]; then
  echo "analysis: no truth.jsonl for $bag (skipping P1)" >&2
  exit 0
fi

bag_stem="$(basename "$bag")"
bag_stem="${bag_stem%.mcap.zstd}"
bag_stem="${bag_stem%.mcap}"
REPLAY_OUT="${ANALYSIS_ROOT}/${STAMP:-$bag_stem}"

echo "analysis: P1 bag=$bag truth=$truth out=$REPLAY_OUT"
p1=("$PYTHON" -m evader_py.host.analyze "$bag" --truth "$truth" --out "$REPLAY_OUT")
if [ -f "$PARAMS" ]; then
  p1+=(--params "$PARAMS")
fi
set +e
"${p1[@]}"
p1_status=$?
set -e
if [ "$p1_status" -ne 0 ]; then
  # Empty bags (no filter steps) are a track outcome, not a Compose failure.
  # Quarantine the attempted out dir so P2-P4 skip it; keep exit 0 for the one-shot.
  mkdir -p "$REPLAY_OUT"
  printf '%s\n' "{\"reason\":\"p1_failed\",\"status\":${p1_status}}" >"$REPLAY_OUT/quarantine.json"
  echo "analysis: P1 failed (exit $p1_status); quarantined $REPLAY_OUT (skipping P2-P4 refresh)" >&2
  exit 0
fi

REPLAY_DIRS=()
for d in "$ANALYSIS_ROOT"/*; do
  [ -d "$d" ] || continue
  base="$(basename "$d")"
  # Skip pipeline outputs and quarantined evidence (sim integrity rule 10).
  case "$base" in
    pool_latest|mc_latest|grade_latest|quarantine|param_stats) continue ;;
  esac
  [ -f "$d/quarantine.json" ] && continue
  if [ -f "$d/source.json" ] && [ -f "$d/noise.json" ] && [ -f "$d/estimates.jsonl" ] && [ -f "$d/truth.jsonl" ]; then
    REPLAY_DIRS+=("$d")
  fi
done

if [ "${#REPLAY_DIRS[@]}" -eq 0 ]; then
  echo "analysis: no valid replay folders under $ANALYSIS_ROOT" >&2
  exit 0
fi

POOL_OUT="${ANALYSIS_ROOT}/pool_latest"
MC_OUT="${ANALYSIS_ROOT}/mc_latest"
GRADE_OUT="${ANALYSIS_ROOT}/grade_latest"

echo "analysis: P2 pool (${#REPLAY_DIRS[@]} replays) -> $POOL_OUT"
"$PYTHON" -m evader_py.host.pool "${REPLAY_DIRS[@]}" --out "$POOL_OUT"

echo "analysis: P3 simulate (draws=$MC_DRAWS seed=$MC_SEED jobs=${MC_JOBS:-auto}) -> $MC_OUT"
p3=("$PYTHON" -m evader_py.host.simulate "${REPLAY_DIRS[@]}" --pool "$POOL_OUT" --draws "$MC_DRAWS" --seed "$MC_SEED" --out "$MC_OUT")
if [ -n "$MC_JOBS" ]; then
  p3+=(--jobs "$MC_JOBS")
fi
"${p3[@]}"

echo "analysis: P4 grade -> $GRADE_OUT"
"$PYTHON" -m evader_py.host.grade "${REPLAY_DIRS[@]}" --mc "$MC_OUT" --out "$GRADE_OUT"

echo "analysis: done grade=$GRADE_OUT/verdict.json"
