#!/bin/bash
# Run a test over its cases (fresh stack per case). find-car then writes its set verdict.
# Usage (from sim/):
#   ./run_set.sh smoke
#   ./run_set.sh find-car [2m_north 3m_east 2m_south_2m_west 1m_north_3m_west]
#   ./run_set.sh track-car [square_slow square_fast]
cd "$(dirname "$0")"
export USERNAME="${USERNAME:-$(id -un)}"
export USER_UID="${USER_UID:-$(id -u)}"
export USER_GID="${USER_GID:-$(id -g)}"
# Keep the Mac awake while the tests run. Closing the lid on battery still sleeps the Mac;
# the run then pauses and carries on when it wakes.
if [ -z "$RUN_SET_AWAKE" ] && command -v caffeinate >/dev/null; then
  export RUN_SET_AWAKE=1; exec caffeinate -i "$0" "$@"
fi
PROJECT="-p sim"
export TEST=${1:?usage: ./run_set.sh smoke|find-car|track-car [cases]}; shift
case $TEST in
  smoke) CASES=${*:-2m_north} ;;
  find-car) CASES=${*:-2m_north 3m_east 2m_south_2m_west 1m_north_3m_west} ;;
  track-car) CASES=${*:-square_slow square_fast} ;;
  *) echo "unknown test $TEST" >&2; exit 2 ;;
esac
# Rebuild the companion when evader-py or the image changed. A cached build is a no-op.
docker compose $PROJECT --profile test build companion
for c in $CASES; do
  export CASE=$c
  # Date and time of this case: names the companion's bag and the truth file next to it.
  export STAMP=$(date +%Y-%m-%d_%H-%M-%S)
  mkdir -p "results/$TEST/$c/companion"
  echo "=== $TEST, case $c (all logs: sim/results/$TEST/$c/) ==="
  # Only the scenario's progress is shown here; every service still writes its own log file.
  docker compose $PROJECT --profile test up --abort-on-container-exit --exit-code-from "$TEST" \
    --attach "$TEST" --quiet-pull 2>&1 | grep --line-buffered -v -E '^ *(Container|Network) |^\[\+\]|orphan containers'
  docker compose $PROJECT --profile test down >/dev/null 2>&1
done
if [ "$TEST" = find-car ]; then
  docker compose $PROJECT --profile summary run --rm --no-deps summary 2>&1 | grep --line-buffered -v -E '^ *(Container|Network) |^\[\+\]|orphan containers'
fi
