#!/bin/sh
# Each process starts a new physics world, particle filter and ROS graph.
set -u
image=${IMAGE:-warehouse:m3}
mkdir -p captures
failed=0
trial() {
    name=$1
    shift
    echo "Running $name"
    log="captures/$name.log"
    docker run --rm --network none "$image" timeout 300 python3 -u run.py --evaluate "$@" > "$log" 2>&1 || failed=1
    grep '^RESULT ' "$log" || { tail -20 "$log"; failed=1; }
}
i=1
while [ "$i" -le "${TRIALS:-10}" ]; do
    if [ "$i" = 1 ]; then
        trial "delivery-$i" --tasks deliver pickup
    else
        trial "delivery-$i" --tasks deliver
    fi
    i=$((i+1))
done
trial blocked --blocked --tasks deliver
trial intermediate --tasks intermediate
trial unreachable --tasks unreachable
trial cancel --tasks cancel
exit "$failed"
