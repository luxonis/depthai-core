#!/bin/bash
# Runs the stability test on the testbed's RVC4 device as an OAK app (tests/stability/oakapp.toml) and exits with its exit code.
# Usage: run_hil_stability_standalone.sh <depthai version or "latest"> <protocol: tcpip> <timeout in hours or "unlimited"> <wheel dir with linux arm64 wheels>

DEPTHAI_VERSION="$1"
WHEEL_DIR="$4"
# oakctl 0.33.0 is the first that shows the exit code of an app (oakctl app status)
OAKCTL_VERSION=0.34.0
APP_IDENTIFIER=com.luxonis.depthai_stability_test

if [[ "$2" != tcpip ]]; then
    echo "standalone mode needs the tcpip protocol, not $2"
    exit 1
fi

APP_DIR=$(mktemp -d) || exit 1
cp tests/stability/oakapp.toml tests/stability/oakapp_entrypoint.sh tests/stability/stability_test_depthai.py "$APP_DIR"/ || exit 1
if [ -d "$WHEEL_DIR" ]; then
    mkdir "$APP_DIR/wheels" && cp "$WHEEL_DIR"/*.whl "$APP_DIR/wheels/" || exit 1
    for wheel in "$APP_DIR"/wheels/*.whl; do
        echo "/app/wheels/${wheel##*/}"
    done > "$APP_DIR/requirements.txt"
elif [ -z "$DEPTHAI_VERSION" ] || [ "$DEPTHAI_VERSION" == "latest" ]; then
    echo depthai > "$APP_DIR/requirements.txt"
else
    printf '%s\n' "--extra-index-url https://artifacts.luxonis.com/artifactory/luxonis-python-release-local/" \
        "--extra-index-url https://artifacts.luxonis.com/artifactory/luxonis-python-snapshot-local/" \
        "depthai==$DEPTHAI_VERSION" > "$APP_DIR/requirements.txt"
fi

# hil_framework installs oakctl in ~/.local/bin. The testbed has no root, so skip the USB service and the udev rules.
PATH="$HOME/.local/bin:$PATH"
if [[ "$(oakctl --version 2>/dev/null)" != "oakctl $OAKCTL_VERSION" ]]; then
    oakctl self-update --version "$OAKCTL_VERSION" --skip-usbd --skip-udev < /dev/null || exit 1
fi

# HIL sets HIL_CAMERA_MXID to the testbed's devices. Not on a terminal, oakctl fails instead of asking for a password.
oak() {
    oakctl "$@" ${HIL_CAMERA_MXID:+--device "${HIL_CAMERA_MXID%%,*}"} < /dev/null
}
app_ids() {
    oak app list --format json | python3 -c 'import json, sys; [print(a["app_id"]) for a in json.load(sys.stdin) if a["identifier"] == sys.argv[1]]' "$APP_IDENTIFIER"
}
remove_apps() {
    for id in $(app_ids); do
        oak app stop "$id" > /dev/null 2>&1
        oak app uninstall "$id" > /dev/null
    done
}
# Removes the app also when the run is closed (Ctrl+C) or fails, and the app of an earlier run that was cut off.
# The cleanup ignores further signals (a second Ctrl+C, the SIGHUP of a closed session), and so do its oakctl calls.
trap 'trap "" INT TERM HUP; remove_apps; rm -rf "$APP_DIR"' EXIT
trap 'exit 130' INT TERM HUP
remove_apps

# The first device crash ends the run, as in peripheral mode
ENV_ARGS=(--env DEPTHAI_RECONNECT_TIMEOUT=0)
if [[ -n "$3" && "$3" != unlimited ]]; then
    ENV_ARGS+=(--env "STABILITY_TIMEOUT=$3")
fi
# Not enabled, so the test does not start again after a device reboot
oak app install "$APP_DIR" --start false --enable false "${ENV_ARGS[@]}" || exit 1
APP_ID=$(app_ids | tail -n1)
oak app start "$APP_ID" || exit 1

# oakctl app logs returns when the app stops, and also when the connection to the device drops: follow it again
# while the app runs. A device that stays unreachable (e.g. it did not boot again) fails the run after 30 minutes.
TAIL=1000000
UNREACHABLE_SINCE=""
while true; do
    oak app logs "$APP_ID" --tail "$TAIL"
    TAIL=0
    STATUS=$(oak app status "$APP_ID" --format json)
    if [[ -z "$STATUS" ]]; then
        UNREACHABLE_SINCE=${UNREACHABLE_SINCE:-$SECONDS}
        if (( SECONDS - UNREACHABLE_SINCE > 1800 )); then
            echo "The device has been unreachable for 30 minutes"
            exit 1
        fi
    elif [[ "$STATUS" != *'"status":"running"'* ]]; then
        break
    else
        UNREACHABLE_SINCE=""
    fi
    sleep 10
done

# The test passed only if it says so: an app that stopped without an exit code (e.g. the device rebooted) failed
echo "$STATUS"
# Read the lines whole: a pipe into grep -q closes early, and oakctl panics on the broken pipe
LAST_LINES=$(oak app logs "$APP_ID" --no-follow --tail 5)
if [[ "$LAST_LINES" == *"STABILITY TEST PASSED"* ]]; then
    exit 0
fi
REASON=$(python3 -c 'import json, sys; print(json.load(sys.stdin).get("reason") or "")' <<< "$STATUS")
[[ "$REASON" =~ ^Application\ exited\ with\ code\ ([0-9]+)$ ]] && exit "${BASH_REMATCH[1]}"
exit 1
