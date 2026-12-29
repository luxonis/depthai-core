#!/bin/bash
# Installs the vcpkg ports of a wheel build without building the wheel: runs the CMake configure of
# bindings/python/setup.py (DEPTHAI_CONFIGURE_ONLY=1), which installs the vcpkg manifest.
#
# The package ABIs must be the same as in the wheel jobs of python-main.yml, so the other jobs can use the
# archives. Run it with the same runner image, container, tools and DEPTHAI_BUILD_* environment as the
# wheel job. The Python version has no effect on the package ABIs.
#
# `pip wheel` installs the build requirements of pyproject.toml, with its cmake pin, and puts them first on PATH.
# vcpkg uses the first CMake on PATH: on Windows its version is part of every package ABI, and with
# VCPKG_FORCE_SYSTEM_BINARIES (Linux arm64) that CMake builds the ports. So this script does the same.
#
# The configure runs up to 3 times, so a network error (for example a failed download of a port source) does not
# stop the job. The ports that an earlier attempt built stay installed, so the next attempt does not build them again.
#
# Usage: wheel_vcpkg_ports.sh [<python executable>]   (default: python)
set -euo pipefail

python="${1:-python}"
attempts=3

cd "$(dirname "$0")/.."

# The scripts directory of this Python first on PATH, as in the pip build environment of the wheel job.
scripts=$("$python" -c 'import sysconfig; print(sysconfig.get_path("scripts"))')
if command -v cygpath >/dev/null 2>&1; then
  scripts=$(cygpath -u "$scripts")
fi
export PATH="$scripts:$PATH"

"$python" -m pip install --upgrade pip
"$python" - <<'EOF'
import importlib.metadata, shutil, subprocess, sys, tomllib
with open("pyproject.toml", "rb") as f:
    requires = tomllib.load(f)["build-system"]["requires"]
subprocess.check_call([sys.executable, "-m", "pip", "install", *requires])
want = importlib.metadata.version("cmake")
cmake = shutil.which("cmake")
have = subprocess.check_output([cmake, "--version"], text=True).split()[2]
if have != want:
    print(f"::error::The first cmake on PATH is {cmake} ({have}); pyproject.toml gives cmake {want}.")
    sys.exit(1)
print(f"cmake {have} from the build requirements: {cmake}")
EOF

for ((attempt = 1; attempt <= attempts; attempt++)); do
  if DEPTHAI_CONFIGURE_ONLY=1 "$python" setup.py build_py build_ext; then
    exit 0
  fi
  if [[ "$attempt" -lt "$attempts" ]]; then
    echo "::warning::The configure (vcpkg install) failed, attempt $attempt of $attempts. The next attempt starts in 60 s."
    # A failed configure can leave bad entries in the CMake cache. vcpkg_installed and the archives stay.
    rm -rf build/temp.*/CMakeCache.txt build/temp.*/CMakeFiles build/temp.*/Release/CMakeCache.txt build/temp.*/Release/CMakeFiles
    sleep 60
  fi
done
echo "::error::The configure (vcpkg install) failed $attempts times."
exit 1
