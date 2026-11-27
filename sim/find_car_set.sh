#!/bin/bash
# Run the find-the-car placement set (fresh stack per case), then write the set summary.
# Usage (from sim/): ./find_car_set.sh [P1 P2 P3 P4]
cd "$(dirname "$0")"
CASES=${*:-P1 P2 P3 P4}
for c in $CASES; do
  CASE=$c docker compose --profile find-car up --abort-on-container-exit --exit-code-from scenario
  echo "case $c exit $?"
  CASE=$c docker compose --profile find-car down
done
docker compose --profile find-car-summary run --rm --no-deps summary
