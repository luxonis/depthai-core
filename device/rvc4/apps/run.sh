#!/bin/sh
# Runs a program that is a device itself (depthai-python, a C++ app) with the environment of the firmware process.
# Usage: run.sh depthai-python app.py [args], from a folder with the programs, the DSP skels and scripts/env_set.sh.
here=$(dirname "$(readlink -f "$0")")
. "$here/scripts/env_set.sh" > /dev/null
program=$1
shift
exec "$here/$program" "$@"
