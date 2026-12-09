#!/bin/bash
# Wait mode (dai-serve started by hand on B) and group mode (both devices run the same script).
. "$(dirname "$0")/hil_env.sh"
A=$1; B=$2; SERIAL_A=$3; SERIAL_B=$4
RT=/data/dai2dai/runtime/3.13.0
DEVENV="PYTHONPATH=$RT/site:$RT/pkg DEPTHAI_DEVICE_NAME_LIST=127.0.0.1"
HERE="$(cd "$(dirname "$0")/.." && pwd)"

echo "=== wait mode: start dai-serve on $B by hand, the master launches $A and waits for $B"
$ADB -s $SERIAL_B shell "cd /data/dai2dai && $DEVENV DAI2DAI_ROLE=device nohup python3 -u -m dai2dai.serve --port 11600 --once --apps /data/dai2dai/apps --pidfile /data/dai2dai/serve-11600.pid > /data/dai2dai/serve-manual.log 2>&1 < /dev/null &"
cd "$HERE/examples/launched"
APP_WAIT_SECOND=1 APP_SECONDS=5 timeout 120 $PY main.py $A $B 2>&1 | grep -v "USB protocol" | grep -E "dai-serve \(|collective|first result|RESULT"

echo "=== group mode: install the same app on both devices, start both; $A is the master"
for s in $SERIAL_A $SERIAL_B; do
  $ADB -s $s shell "rm -rf /data/dai2dai/groupapp && mkdir -p /data/dai2dai/groupapp"
  $ADB -s $s push "$HERE/examples/group/app.py" "$HERE/examples/group/nodes.py" /data/dai2dai/groupapp/ > /dev/null
done
for s in $SERIAL_B $SERIAL_A; do
  $ADB -s $s shell "cd /data/dai2dai/groupapp && $DEVENV DAI2DAI_DEVICES=$A,$B APP_SECONDS=10 nohup python3 -u app.py > /data/dai2dai/group.log 2>&1 < /dev/null &"
  sleep 1
done
sleep 22
for s in $SERIAL_A $SERIAL_B; do
  echo "--- $s"
  $ADB -s $s shell "grep -v 'USB protocol' /data/dai2dai/group.log | grep -vE '^pairs [0-9]+:' | tail -9; grep -E '^pairs' /data/dai2dai/group.log | tail -1"
done
