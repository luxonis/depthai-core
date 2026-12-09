#!/bin/bash
# dai2dai through the dai2dai gate, run on the master: cold or warm start, a Python edit, a C++ edit,
# a new Python dependency, and a crash of one device's app session through the gate API.
set -u
A=$1; B=$2
cd "$(dirname "$0")/../examples/full"
export PYTHONPATH=$(cd ../.. && pwd)
PY=${PY:-python3}
pass=0; fail=0
check() { if grep -q -- "$2" /tmp/d2d-full.txt; then echo "PASS $1"; pass=$((pass+1)); else echo "FAIL $1 (missing: $2)"; fail=$((fail+1)); fi; }
nocheck() { if grep -q -- "$2" /tmp/d2d-full.txt; then echo "FAIL $1 (found: $2)"; fail=$((fail+1)); else echo "PASS $1"; pass=$((pass+1)); fi; }
run() {
  timeout 400 env APP_SECONDS=${SECS:-5} $PY main.py $A $B 2>&1 | grep -v "USB protocol" > /tmp/d2d-full.txt
  grep -E "C\+\+ nodes|uploaded layer|synced|collective|TIMING|RESULT last" /tmp/d2d-full.txt | sed -e 's/^\[dai2dai [0-9:.]*\] /  /' | cut -c1-200
}
cp nodes.py /tmp/d2d-nodes.py; cp cpp/frame_stats.cpp /tmp/d2d-cpp.cpp; cp requirements.txt /tmp/d2d-req.txt
restore() { cp /tmp/d2d-nodes.py nodes.py; cp /tmp/d2d-cpp.cpp cpp/frame_stats.cpp; cp /tmp/d2d-req.txt requirements.txt; }
trap restore EXIT

echo "=== start (layers upload only if a gate lacks them)"; run
check "the pipeline runs on both devices" "RESULT last cpp {"

echo "=== warm start, nothing changed"; run
nocheck "no layer is uploaded again" "uploaded layer"
check "no file is sent" "synced: 0 changed files"
check "no C++ rebuild" "aarch64 up to date"

echo "=== Python-only edit (nodes.py)"
LABEL="edit-$(date +%s)"; sed -i "s/^LABEL = .*/LABEL = \"$LABEL\"/" nodes.py; run
check "one file is sent" "synced: 1 changed files"
check "no C++ rebuild" "aarch64 up to date"
nocheck "no layer is uploaded" "uploaded layer"
check "device A runs the edited code" "'label': '$LABEL'"

echo "=== C++ edit (frame_stats.cpp)"
VER=$(( $(date +%s) % 1000 + 2 )); sed -i "s/kStatsVersion = [0-9]*/kStatsVersion = $VER/" cpp/frame_stats.cpp; run
check "the aarch64 library is rebuilt" "aarch64 rebuilt"
check "only the source and the two libraries are sent" "synced: 3 changed files"
nocheck "no layer is uploaded" "uploaded layer"
check "device B runs the new C++ code" "'cpp': $VER,"

echo "=== new Python dependency (requirements.txt)"
$PY - "$A" "$B" <<'PYEOF'
import json, sys, urllib.request
for host in sys.argv[1:]:
    base = "http://%s:11492/api/v1/apps/layers" % host
    for name in json.load(urllib.request.urlopen(base))["layers"]:
        if name.startswith("deps-"):
            urllib.request.urlopen(urllib.request.Request("%s/%s" % (base, name), method="DELETE"))
            print("  removed layer %s from %s" % (name, host))
PYEOF
echo "tabulate==0.9.0" >> requirements.txt; run
check "a new dependency layer is uploaded" "uploaded layer deps-"
nocheck "the depthai runtime is not uploaded again" "uploaded layer depthai-"
check "device A imports the new package" "'extra': {'tabulate': '0.9.0'}"

echo "=== crash: stop device B's app session through its gate"
( sleep 12; $PY - "$B" <<'PYEOF'
import json, sys, urllib.request
base = "http://%s:11492/api/v1/apps/sessions" % sys.argv[1]
running = [s for s in json.load(urllib.request.urlopen(base))["sessions"] if s["state"] == "RUNNING"]
for s in running:
    urllib.request.urlopen(urllib.request.Request("%s/%s" % (base, s["id"]), method="DELETE"))
    print("  stopped app session %s on %s" % (s["id"], sys.argv[1]))
PYEOF
) &
SECS=40 run; wait
check "the master stops every device" "stopping every device:.*$B"
check "the script sees the pipeline stop" "RESULT running=False"

echo "passed $pass, failed $fail"
[ $fail -eq 0 ]
