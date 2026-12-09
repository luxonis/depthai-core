#!/bin/sh
# On the OAK4: run the depthai-gate from /data/dai2dai-gate/site in place of depthai_gate.service.
VERSION=$1
mkdir -p /data/dai2dai-gate/site/depthai_gate-$VERSION.dist-info
printf 'Metadata-Version: 2.1\nName: depthai_gate\nVersion: %s\n' "$VERSION" > /data/dai2dai-gate/site/depthai_gate-$VERSION.dist-info/METADATA
systemctl stop dai2dai-gate 2>/dev/null
systemctl reset-failed dai2dai-gate 2>/dev/null
systemctl stop depthai_gate
systemd-run --unit=dai2dai-gate --setenv=PYTHONPATH=/data/dai2dai-gate/site /usr/bin/python3 /usr/bin/depthai_gate
sleep 4
python3 /data/dai2dai-gate/check_gate.py
