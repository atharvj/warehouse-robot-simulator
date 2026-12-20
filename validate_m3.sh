#!/bin/sh
# Run from the checkout. Every test gets a new ROS graph and simulator.
set -u
image=${IMAGE:-warehouse:m3}
mkdir -p captures/m3-tests
failed=0
trial() {
    name=$1
    shift
    echo "Running $name"
    log="captures/m3-tests/$name.log"
    docker run --rm --network none "$image" timeout 180 python3 -u run.py --tasks deliver --evaluate "$@" > "$log" 2>&1 || failed=1
    grep '^RESULT ' "$log" || { tail -20 "$log"; failed=1; }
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
