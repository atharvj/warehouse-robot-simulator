#!/bin/sh
# Run each trial in a fresh container and report failures after all trials.
set -eu
failed=0
trial() {
    name=$1
    shift
    ./check.sh "$name" --evaluate "$@" || failed=1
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
