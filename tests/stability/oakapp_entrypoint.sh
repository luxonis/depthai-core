#!/bin/bash
# Entrypoint of the stability OAK app: runs the test with STABILITY_TIMEOUT (hours) and exits with its exit code.
# The script is PID 1, which ignores signals without a handler: pass the SIGTERM of `oakctl app stop` to the test as Ctrl+C.
# Without job control, bash starts a background command with SIGINT ignored, and Python keeps it ignored: enable it.
set -m
python3.12 -u /app/stability_test_depthai.py ${STABILITY_TIMEOUT:+--timeout "$STABILITY_TIMEOUT"} &
TEST_PID=$!
trap 'kill -INT "$TEST_PID"' TERM INT
wait "$TEST_PID"
CODE=$?
# A signal interrupts wait: wait again until the test exits
while kill -0 "$TEST_PID" 2>/dev/null; do
    wait "$TEST_PID"
    CODE=$?
done
exit "$CODE"
