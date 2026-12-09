#!/bin/sh
# On the OAK4: stop the dai2dai gate, start the system gate again and remove everything the POC left in /data.
systemctl stop dai2dai-gate 2>/dev/null
systemctl reset-failed dai2dai-gate 2>/dev/null
systemctl start depthai_gate
rm -rf /data/depthai-gate/apps /data/dai2dai
sleep 4
python3 /data/dai2dai-gate/check_gate.py
rm -rf /data/dai2dai-gate
