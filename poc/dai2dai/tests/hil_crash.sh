#!/bin/bash
# Kill device B's dai-serve while a launched pipeline runs; the master must stop every device.
. "$(dirname "$0")/hil_env.sh"
A=$1; B=$2; SERIAL_B=$3; SERIAL_A=$4
cd "$(dirname "$0")/../examples/launched"
APP_SECONDS=30 timeout 120 $PY main.py $A $B > /tmp/d2d-crash.txt 2>&1 &
MAIN=$!
sleep 9
echo "killing dai-serve on $B at $(date +%T.%N | cut -c1-12)"
$ADB -s $SERIAL_B shell 'kill -9 $(cat /data/dai2dai/serve-11600.pid)'
wait $MAIN
grep -v "USB protocol" /tmp/d2d-crash.txt | grep -vE "^t=" | tail -8
sleep 2
echo "--- device A after the crash"
$ADB -s $SERIAL_A shell 'tail -4 /data/dai2dai/serve-11600.log; P=$(cat /data/dai2dai/serve-11600.pid 2>/dev/null); if kill -0 $P 2>/dev/null; then echo "dai-serve still running"; else echo "dai-serve exited"; fi'
