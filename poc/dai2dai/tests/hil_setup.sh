#!/bin/bash
# Prepare a HIL session container: adb, a venv with depthai, and the depthai aarch64 runtime for the OAK4.
set -e
cd ~/work
[ -x platform-tools/adb ] || { curl -fsSL -o pt.zip https://dl.google.com/android/repository/platform-tools-latest-linux.zip && python3 -c "import zipfile; zipfile.ZipFile('pt.zip').extractall('.')" && chmod +x platform-tools/adb; }
[ -x venv/bin/python ] || { python3 -m venv venv && venv/bin/pip install -q depthai==3.13.0 numpy; }
if [ ! -f rt/site/depthai.cpython-310-aarch64-linux-gnu.so ]; then
  venv/bin/pip download -q depthai==3.13.0 --no-deps --only-binary=:all: --platform manylinux_2_28_aarch64 --python-version 3.10 -d whl
  rm -rf rt && mkdir -p rt/site
  python3 - <<'PY'
import glob, zipfile
z = zipfile.ZipFile(glob.glob("whl/depthai-3.13.0-*aarch64.whl")[0])
for n in z.namelist():
    if n.startswith(("depthai.libs/", "depthai/")) or n == "depthai.cpython-310-aarch64-linux-gnu.so":
        z.extract(n, "rt/site")
PY
fi
platform-tools/adb devices -l | tail -n +2
for s in $(platform-tools/adb devices | awk 'NR>1 && $2=="device" {print $1}'); do
  echo "$s $(platform-tools/adb -s $s shell 'ip -4 -o addr show eth0' | awk '{print $4}')"
done
