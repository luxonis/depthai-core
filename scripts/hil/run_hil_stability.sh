#!/bin/bash
# Runs the stability test on the testbed's device.
# Usage: run_hil_stability.sh <depthai version or "latest"> <protocol: tcpip|usb> <timeout in hours or "unlimited"> <wheel dir> [platform: rvc4|rvc2] [mode: peripheral|standalone]

if [[ "$6" == standalone ]]; then
    exec scripts/hil/run_hil_stability_standalone.sh "$@"
fi

# Get depthai version from input argument or print message
DEPTHAI_VERSION="$1"

RELEASE_URL="https://artifacts.luxonis.com/artifactory/luxonis-python-release-local/"
SNAPSHOT_URL="https://artifacts.luxonis.com/artifactory/luxonis-python-snapshot-local/"
WHEEL_DIR="$4"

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

# The platform and protocol select the device; the stability script picks its pipeline by the device's platform.
export DEPTHAI_PLATFORM="${5:-rvc4}"
export DEPTHAI_PROTOCOL="${2:-tcpip}"
export DISPLAY=:99
# The first device crash ends the run: no reconnection. depthai still saves the crash dump first and logs its path.
export DEPTHAI_RECONNECT_TIMEOUT=0
# The testbed host's web server publishes the stability logs from /var/www/html/logs. A crash dump saved there gets a link,
# http://<testbed host>/logs/crashdumps/<file>, which the HIL stability server posts to Slack when the run ends.
CRASHDUMP_DIR=/var/www/html/logs/crashdumps
if mkdir -p "$CRASHDUMP_DIR" && [ -w "$CRASHDUMP_DIR" ]; then
    export DEPTHAI_CRASHDUMP="$CRASHDUMP_DIR"
else
    echo "Cannot write $CRASHDUMP_DIR; crash dumps stay in ~/.cache/depthai/crashdumps"
fi

TIMEOUT_ARGS=()
if [[ -n "$3" && "$3" != unlimited ]]; then
    TIMEOUT_ARGS=(--timeout "$3")
fi

# -u: the log is read while the test runs
python -u tests/stability/stability_test_depthai.py "${TIMEOUT_ARGS[@]}"
