#!/bin/sh
# Run one isolated test. Keep the Docker status even when the log contains a result.
set -eu
name=$1
shift
log="captures/$name.log"
mkdir -p "$(dirname "$log")"
echo "Running $name"
start=$(date +%s)
status=0
docker run --rm --network none "${IMAGE:-warehouse:local}" timeout -k 10 "${LIMIT:-300}" python3 -u run.py "$@" > "$log" 2>&1 || status=$?
echo "Wall time $(( $(date +%s) - start )) s"
if [ "$status" -ne 0 ]; then
    tail -100 "$log"
    exit "$status"
fi
if grep -q '^RESULT .*"passed": false' "$log"; then
    tail -80 "$log"
    exit 1
fi
grep -E '^(PASS|RESULT) ' "$log" || { tail -40 "$log"; exit 1; }
