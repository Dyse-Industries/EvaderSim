#!/usr/bin/env bash
# Post-run analysis launch. The analysis Compose service starts this file.
# Resolves the closed bag + truth when P1 is requested, then runs evader_py.host.postrun.
# Default stages: P1 only. Set EVADER_ANALYSIS_STAGES=p1-p4 (or p2-p4) for cohort scoring.
# Env: TEST, CASE, STAMP, RUN. Optional: EVADER_SKIP_ANALYSIS=1, PARAMS, MC_DRAWS, MC_SEED, MC_WORLD,
#      EVADER_ANALYSIS_STAGES.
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
  export PYTHONPATH="${REPO_ROOT}/evader-py/src${PYTHONPATH:+:$PYTHONPATH}"
else
  RUN="${RUN:-${SIM_ROOT}/results/${TEST:-sim}/${CASE:-session}}"
  ANALYSIS_ROOT="${ANALYSIS_ROOT:-${SIM_ROOT}/results/analysis}"
  PARAMS="${PARAMS:-/opt/sim.yaml}"
  export PYTHONPATH="/opt/evader-py/src${PYTHONPATH:+:$PYTHONPATH}"
fi

TEST="${TEST:-sim}"
CASE="${CASE:-session}"
STAMP="${STAMP:-}"
MC_DRAWS="${MC_DRAWS:-20}"
MC_SEED="${MC_SEED:-0}"
MC_WORLD="${MC_WORLD:-ideal}"
MC_JOBS="${MC_JOBS:-}"
STAGES="${EVADER_ANALYSIS_STAGES:-p1}"
PYTHON="${PYTHON:-/opt/venv/bin/python}"
if [ ! -x "$PYTHON" ]; then
  PYTHON=python3
fi

need_p1=0
case ",${STAGES}," in
  *,p1,*|*,p1-p4,*) need_p1=1 ;;
esac

postrun=(
  "$PYTHON" -m evader_py.host.postrun
  --analysis-root "$ANALYSIS_ROOT"
  --stages "$STAGES"
  --draws "$MC_DRAWS"
  --seed "$MC_SEED"
  --world "$MC_WORLD"
)

if [ "$need_p1" -eq 1 ]; then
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
  bag_stem="${bag_stem%_0}"
  REPLAY_OUT="${ANALYSIS_ROOT}/runs/${STAMP:-$bag_stem}"

  postrun+=(--bag "$bag" --truth "$truth" --replay-out "$REPLAY_OUT")
  if [ -f "$PARAMS" ]; then
    postrun+=(--params "$PARAMS")
  fi
  echo "analysis: stages=$STAGES bag=$bag truth=$truth out=$REPLAY_OUT"
else
  echo "analysis: stages=$STAGES (no P1; using existing runs under $ANALYSIS_ROOT/runs)"
fi

if [ -n "$MC_JOBS" ]; then
  postrun+=(--jobs "$MC_JOBS")
fi

set +e
"${postrun[@]}"
status=$?
set -e
if [ "$status" -ne 0 ]; then
  echo "analysis: postrun exited $status" >&2
  exit 0
fi
echo "analysis: done stages=$STAGES"
