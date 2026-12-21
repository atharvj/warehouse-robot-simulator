#!/bin/sh
# Run each trial in a fresh container and report failures after all trials.
set -eu
failed=0
trial() {
    name=$1
    shift
    LIMIT=180 ./check.sh "survey-tests/$name" --tasks deliver --evaluate "$@" || failed=1
}
i=1
while [ "$i" -le "${MAP_TRIALS:-5}" ]; do
    trial "map-$i" --map maps/warehouse.yaml
    i=$((i+1))
done
i=1
while [ "$i" -le "${FAULT_TRIALS:-2}" ]; do
    for fault in permanent stale invalid loss control; do
        trial "$fault-$i" --fault "$fault"
    done
    i=$((i+1))
done
exit "$failed"
