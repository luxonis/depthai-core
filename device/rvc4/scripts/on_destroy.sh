#!/bin/bash

echo "ON DESTROY CALLED"

# The UDP timesync (src/Timesync.cpp, QOS_CPUS / QOS_RESUME_LATENCY_US) keeps CPU0-2 and CPU4 out of deep idle while the
# session runs. The gate kills the firmware right after this hook, so release that hold here (only values it set).
for c in 0 1 2 4; do
    f=/sys/devices/system/cpu/cpu$c/power/pm_qos_resume_latency_us
    [ "$(cat $f 2>/dev/null)" = "100" ] && echo 0 > $f
done
SCRIPT_DIR="$(dirname "$0")"
# The supervisor may terminate the process before its C++ destructors run.
rm -rf -- "$SCRIPT_DIR"/../.depthai-udo-*
. "$SCRIPT_DIR/gate_version.sh"
gate_version_current="$(gate_version_get)"
gate_version_limit="0.0.24"
if [ "$(gate_version_to_num $gate_version_current)" -lt "$(gate_version_to_num $gate_version_limit)" ]
then
    echo "$gate_version_current is smaller than $gate_version_limit"
    echo starting qmmf-server
    systemctl start qmmf-server
else
    echo "$gate_version_current is NOT smaller than $gate_version_limit. Skipping qmmf-server handling"
fi
