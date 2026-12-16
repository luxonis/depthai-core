#!/bin/bash
# Usage: run_hil_stability.sh <depthai version or "latest"> <protocol: tcpip|usb> <timeout in hours or "unlimited"> <wheel dir> [mode: peripheral|standalone]
# peripheral (the default) runs the test on this machine, which reaches the device over the protocol. standalone
# (tcpip only) runs the test on the device as an OAK app (tests/stability/oakapp.toml) through oakctl; the test
# reaches its own device over the loopback, and the wheel dir holds the linux arm64 wheels.

# Get depthai version from input argument or print message
DEPTHAI_VERSION="$1"

RELEASE_URL="https://artifacts.luxonis.com/artifactory/luxonis-python-release-local/"
SNAPSHOT_URL="https://artifacts.luxonis.com/artifactory/luxonis-python-snapshot-local/"
WHEEL_DIR="$4"
MODE="${5:-peripheral}"

if [[ "$MODE" == standalone ]]; then
    if [[ "${2:-tcpip}" != tcpip ]]; then
        echo "standalone mode needs the tcpip protocol, not $2"
        exit 1
    fi
    # The app directory: the test, its oakapp.toml and the depthai to install in the app
    APP_DIR=$(mktemp -d) || exit 1
    trap 'rm -rf "$APP_DIR"' EXIT
    cp tests/stability/oakapp.toml tests/stability/stability_test_depthai.py "$APP_DIR"/ || exit 1
    if [ -d "$WHEEL_DIR" ]; then
        echo "Installing depthai in the app from $WHEEL_DIR"
        mkdir "$APP_DIR/wheels" && cp "$WHEEL_DIR"/*.whl "$APP_DIR/wheels/" || exit 1
        for wheel in "$APP_DIR"/wheels/*.whl; do
            echo "/app/wheels/${wheel##*/}"
        done > "$APP_DIR/requirements.txt"
    elif [ -z "$DEPTHAI_VERSION" ] || [ "$DEPTHAI_VERSION" == "latest" ]; then
        echo "Installing the latest depthai release in the app"
        echo depthai > "$APP_DIR/requirements.txt"
    else
        echo "Installing depthai==$DEPTHAI_VERSION in the app (checking both release and snapshot artifactories)"
        printf '%s\n' "--extra-index-url $RELEASE_URL" "--extra-index-url $SNAPSHOT_URL" "depthai==$DEPTHAI_VERSION" > "$APP_DIR/requirements.txt"
    fi

    # In the app depthai would find its device over TCP to 127.0.0.1 anyway (oak-agent sets
    # DEPTHAI_DEVICE_NAME_LIST); DEPTHAI_PROTOCOL makes the tested transport explicit, as in peripheral mode
    OAKCTL_ARGS=(app run "$APP_DIR" --env "DEPTHAI_PROTOCOL=${2:-tcpip}")
    # HIL sets HIL_CAMERA_MXID to the testbed's devices; without it oakctl picks the device
    if [[ -n "$HIL_CAMERA_MXID" ]]; then
        OAKCTL_ARGS+=(--device "${HIL_CAMERA_MXID%%,*}")
    fi
    if [[ -n "$3" && "$3" != unlimited ]]; then
        OAKCTL_ARGS+=(--env "STABILITY_TIMEOUT=$3")
    fi
    # hil_framework installs oakctl in ~/.local/bin. Not on a terminal, oakctl fails instead of asking for the device
    # password. On Ctrl+C (hil_stability close) it stops the app. It exits with the app's exit code; if it loses the
    # connection, it exits with an error and the test may still run on the device (oakctl app logs/stop 000).
    PATH="$PATH:$HOME/.local/bin"
    oakctl "${OAKCTL_ARGS[@]}" < /dev/null
    exit
elif [[ "$MODE" != peripheral ]]; then
    echo "unknown mode $MODE"
    exit 1
fi

if [ -d "$WHEEL_DIR" ]; then
    echo "Installing depthai from $WHEEL_DIR"
    rm -rf venv
    python3 -m venv venv
    source venv/bin/activate
    pip install --no-cache-dir "$WHEEL_DIR"/*.whl
elif [ -z "$DEPTHAI_VERSION" ] || [ "$DEPTHAI_VERSION" == "latest" ]; then
    echo "Using latest depthai"
    source /home/hil/.hil/bin/activate
else
    echo "Installing depthai==$DEPTHAI_VERSION (checking both release and snapshot artifactories)"
    rm -rf venv
    python3 -m venv venv
    source venv/bin/activate
    pip install --no-cache-dir --extra-index-url "$RELEASE_URL" --extra-index-url "$SNAPSHOT_URL" depthai=="$DEPTHAI_VERSION"
fi

export DEPTHAI_PLATFORM=rvc4
export DEPTHAI_PROTOCOL="${2:-tcpip}"
export DISPLAY=:99

TIMEOUT_ARGS=()
if [[ -n "$3" && "$3" != unlimited ]]; then
    TIMEOUT_ARGS=(--timeout "$3")
fi

python tests/stability/stability_test_depthai.py "${TIMEOUT_ARGS[@]}"
