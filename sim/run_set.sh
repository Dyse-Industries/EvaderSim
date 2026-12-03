#!/bin/bash
# Run a test over its declared placements (fresh stack per placement), then write the set verdict.
# Usage (from sim/):
#   ./run_set.sh smoke
#   ./run_set.sh find_car [2m_north 3m_east 2m_south_2m_west 1m_north_3m_west]
cd "$(dirname "$0")"
# Keep the Mac awake while the tests run. Closing the lid on battery still sleeps the Mac;
# the run then pauses and carries on when it wakes.
if [ -z "$RUN_SET_AWAKE" ] && command -v caffeinate >/dev/null; then
  export RUN_SET_AWAKE=1; exec caffeinate -i "$0" "$@"
fi
FILES="-f compose.yaml"
export RESULTS=results
PROJECT=sim-tests
FILES="-p $PROJECT $FILES"
export TEST=${1:?usage: ./run_set.sh smoke|find_car [placements]}; shift
case $TEST in
  smoke) CASES=${*:-2m_north} ;;
  find_car) CASES=${*:-2m_north 3m_east 2m_south_2m_west 1m_north_3m_west} ;;
  *) echo "unknown test $TEST" >&2; exit 2 ;;
esac
for c in $CASES; do
  export CASE=$c
  echo "=== $TEST, placement $c (all logs: sim/$RESULTS/$TEST/$c/) ==="
  # Only the scenario's progress is shown here; every service still writes its own log file.
  docker compose $FILES --profile "$TEST" up --abort-on-container-exit --exit-code-from "$TEST" \
    --attach "$TEST" --quiet-pull 2>&1 | grep --line-buffered -v -E '^ *(Container|Network) |^\[\+\]|orphan containers'
  docker compose $FILES --profile "$TEST" down >/dev/null 2>&1
done
if [ "$RESULTS" = results ]; then
  docker compose -p $PROJECT --profile summary run --rm --no-deps summary 2>&1 | grep --line-buffered -v -E '^ *(Container|Network) |^\[\+\]|orphan containers'
fi
