#!/bin/bash
# deploy|restore the dai2dai gate (depthai-gate branch dai2dai, folder depthai_gate) on OAK4 devices over adb.
ADB=${ADB:-$HOME/work/platform-tools/adb}
ACTION=$1; GATE_SRC=$2; shift 2
HERE="$(cd "$(dirname "$0")" && pwd)"
for s in "$@"; do
  echo "== $s $ACTION"
  if [ "$ACTION" = deploy ]; then
    $ADB -s $s shell "systemctl stop dai2dai-gate 2>/dev/null; rm -rf /data/dai2dai-gate && mkdir -p /data/dai2dai-gate/site"
    $ADB -s $s push "$GATE_SRC/depthai_gate" /data/dai2dai-gate/site/ > /dev/null
    $ADB -s $s push "$HERE/device/gate_start.sh" "$HERE/device/gate_restore.sh" "$HERE/device/check_gate.py" /data/dai2dai-gate/ > /dev/null
    $ADB -s $s shell "sh /data/dai2dai-gate/gate_start.sh 0.0.33+dai2dai"
  else
    $ADB -s $s shell "sh /data/dai2dai-gate/gate_restore.sh"
  fi
done
