#!/bin/bash

pid=$(pgrep -f "$GITHUB_WORKSPACE/venv/bin/hil_runner") || exit 0
pgrep -P "$pid" -f "docker run" > /dev/null || exit 0

kill -INT "$pid"

for _ in $(seq 240); do
  kill -0 "$pid" 2> /dev/null || exit 0
  sleep 1
done

exit 1
