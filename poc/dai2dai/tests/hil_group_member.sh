#!/bin/bash
# Install the group example on this container's OAK4 and start it (stands in for a Hub group deployment).
. "$(dirname "$0")/hil_env.sh"
SERIAL=$1; DEVICES=$2; SECONDS_=${3:-12}
RT=/data/dai2dai/runtime/3.13.0
HERE="$(cd "$(dirname "$0")/.." && pwd)"
$ADB -s $SERIAL shell "P=\$(cat /data/dai2dai/serve-11600.pid 2>/dev/null); [ -n \"\$P\" ] && kill \$P 2>/dev/null; rm -f /data/dai2dai/serve-11600.pid; rm -rf /data/dai2dai/groupapp && mkdir -p /data/dai2dai/groupapp"
$ADB -s $SERIAL push "$HERE/examples/group/app.py" "$HERE/examples/group/nodes.py" /data/dai2dai/groupapp/ > /dev/null
$ADB -s $SERIAL shell "cd /data/dai2dai/groupapp && PYTHONPATH=$RT/site:$RT/pkg DEPTHAI_DEVICE_NAME_LIST=127.0.0.1 DAI2DAI_DEVICES=$DEVICES APP_SECONDS=$SECONDS_ nohup python3 -u app.py > /data/dai2dai/group.log 2>&1 < /dev/null &"
echo "started the group app on $SERIAL"
