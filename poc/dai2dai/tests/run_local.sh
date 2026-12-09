#!/bin/bash
# Runs the dai2dai POC scenarios on one machine, with host-only nodes and local dai-serve processes.
set -u
cd "$(dirname "$0")/.."
PY=${PY:-python3}
export PYTHONPATH=$PWD
export DAI2DAI_LOCAL_APPS=/tmp/d2d-apps
APP=tests/app
pass=0; fail=0
check() { if grep -q -- "$2" "$3"; then echo "PASS $1"; pass=$((pass+1)); else echo "FAIL $1 (missing: $2)"; tail -20 "$3"; fail=$((fail+1)); fi; }
run() { timeout 90 env "$@" $PY $APP/main.py > /tmp/d2d-out.txt 2>&1; grep -v "USB protocol" /tmp/d2d-out.txt > /tmp/d2d.txt; }

rm -rf /tmp/d2d-apps
echo "threshold=1" > $APP/config.txt
run DAI2DAI_LAUNCHER=local APP_MODE=launched APP_DEVICES=127.0.0.1:11610,127.0.0.1:11620 APP_SECONDS=2
files=$(find $APP -type f -not -path '*/__pycache__/*' | wc -l)
check "launched: first run syncs the whole folder" "synced: $files changed files" /tmp/d2d.txt
check "launched: custom node on device 2 gets device 1's frames" "RESULT stats=[1-9]" /tmp/d2d.txt
grep -h "recv" /tmp/dai2dai-serve-11620.log > /tmp/d2d-serve.txt
check "launched: device 2 receives straight from device 1" 'recv \["a",\["n",0\],"out"\]>127.0.0.1:11620' /tmp/d2d-serve.txt

run DAI2DAI_LAUNCHER=local APP_MODE=launched APP_DEVICES=127.0.0.1:11610,127.0.0.1:11620 APP_SECONDS=1
check "launched: unchanged folder sends nothing" "synced: 0 changed files" /tmp/d2d.txt

echo "threshold=2" > $APP/config.txt
run DAI2DAI_LAUNCHER=local APP_MODE=launched APP_DEVICES=127.0.0.1:11610,127.0.0.1:11620 APP_SECONDS=1
check "launched: one changed file sends one file" "synced: 1 changed files" /tmp/d2d.txt
echo "threshold=1" > $APP/config.txt

( sleep 4; pkill -f "dai2dai.serve --port 11620" ) &
run DAI2DAI_LAUNCHER=local APP_MODE=launched APP_DEVICES=127.0.0.1:11610,127.0.0.1:11620 APP_SECONDS=20
wait
check "crash: the master stops the whole pipeline" "stopping every device:.*127.0.0.1:11620" /tmp/d2d.txt
sleep 1
if pgrep -f "dai2dai.serve --port 11610" > /dev/null; then echo "FAIL crash: device 1 still runs"; fail=$((fail+1)); else echo "PASS crash: device 1 stopped too"; pass=$((pass+1)); fi

( env DAI2DAI_LOCAL_APPS=/tmp/d2d-apps $PY -m dai2dai.serve --port 11650 --once --apps /tmp/d2d-apps/11650 > /tmp/d2d-wait.txt 2>&1 ) &
sleep 2
run DAI2DAI_LAUNCHER=local APP_MODE=wait APP_DEVICES=127.0.0.1:11610,127.0.0.1:11650 APP_SECONDS=2 || true
wait
check "wait: the master uses a self-started dai-serve" "127.0.0.1:11650: dai-serve (wait)" /tmp/d2d.txt
check "wait: frames flow" "RESULT stats=[1-9]" /tmp/d2d.txt

rm -rf /tmp/d2d-member && cp -r $APP /tmp/d2d-member
( cd /tmp/d2d-member && DAI2DAI_SELF=127.0.0.1:11640 APP_MODE=group APP_DEVICES=127.0.0.1:11630,127.0.0.1:11640 timeout 60 $PY main.py > /tmp/d2d-member.txt 2>&1 ) &
sleep 1
run DAI2DAI_SELF=127.0.0.1:11630 APP_MODE=group APP_DEVICES=127.0.0.1:11630,127.0.0.1:11640 APP_SECONDS=2
wait
check "group: the member built the same pipeline" "runs the app itself and built the same pipeline" /tmp/d2d.txt
check "group: frames flow" "RESULT stats=[1-9]" /tmp/d2d.txt

echo "threshold=9" > /tmp/d2d-member/config.txt
( cd /tmp/d2d-member && DAI2DAI_SELF=127.0.0.1:11640 APP_MODE=group APP_DEVICES=127.0.0.1:11630,127.0.0.1:11640 timeout 60 $PY main.py > /tmp/d2d-member.txt 2>&1 ) &
sleep 1
run DAI2DAI_SELF=127.0.0.1:11630 APP_MODE=group APP_DEVICES=127.0.0.1:11630,127.0.0.1:11640 APP_SECONDS=2
wait
check "group: a different app build is refused" "runs app build" /tmp/d2d.txt

timeout 60 env DAI2DAI_LAUNCHER=local APP_DEVICES=127.0.0.1:11660 $PY $APP/echo.py > /tmp/d2d-out.txt 2>&1
grep -v "USB protocol" /tmp/d2d-out.txt > /tmp/d2d.txt
check "input queue: the master sends into a node on a device and gets the replies" "echo ok=50/50" /tmp/d2d.txt

echo "passed $pass, failed $fail"
[ $fail -eq 0 ]
