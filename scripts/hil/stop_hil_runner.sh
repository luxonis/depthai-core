#!/bin/bash

hil_runner="$GITHUB_WORKSPACE/venv/bin/hil_runner"

pkill -INT -f "$hil_runner" || exit 0

for _ in $(seq 240); do
  pgrep -f "$hil_runner" > /dev/null || exit 0
  sleep 1
done

exit 1
