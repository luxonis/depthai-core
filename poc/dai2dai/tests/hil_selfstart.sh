#!/bin/bash
# Start dai-serve by hand on this container's OAK4 (a self-started device): upload the runtime and the package if needed.
. "$(dirname "$0")/hil_env.sh"
SERIAL=$1
RT=/data/dai2dai/runtime/3.13.0
if ! $ADB -s $SERIAL shell "test -f $RT/site/depthai.cpython-310-aarch64-linux-gnu.so && echo present" | grep -q present; then
  $ADB -s $SERIAL shell "mkdir -p $RT" && $ADB -s $SERIAL push $DAI2DAI_RUNTIME_SITE $RT/ > /dev/null
fi
$ADB -s $SERIAL shell "rm -rf $RT/pkg && mkdir -p $RT/pkg" && $ADB -s $SERIAL push "$(dirname "$0")/../dai2dai" $RT/pkg/ > /dev/null
$ADB -s $SERIAL shell "P=\$(cat /data/dai2dai/serve-11600.pid 2>/dev/null); [ -n \"\$P\" ] && kill \$P 2>/dev/null; sleep 1; cd /data/dai2dai && PYTHONPATH=$RT/site:$RT/pkg DEPTHAI_DEVICE_NAME_LIST=127.0.0.1 DAI2DAI_ROLE=device nohup python3 -u -m dai2dai.serve --port 11600 --apps /data/dai2dai/apps --pidfile /data/dai2dai/serve-11600.pid > /data/dai2dai/serve-11600.log 2>&1 < /dev/null &"
sleep 3
$ADB -s $SERIAL shell "tail -2 /data/dai2dai/serve-11600.log"
