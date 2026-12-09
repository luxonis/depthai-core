"""Python dependencies: requirements.txt resolved on the master into aarch64 wheels for the device's Python,
packed as one gate layer named after the requirements, so a device downloads nothing and gets each set once.
"""

import glob
import hashlib
import os
import shutil
import subprocess
import sys
import tarfile
import zipfile

from .runtime import log

DEVICE_PYTHON = "3.10"
DEVICE_PLATFORMS = ["manylinux_2_28_aarch64", "manylinux_2_17_aarch64", "manylinux2014_aarch64", "linux_aarch64"]
CACHE = os.path.expanduser(os.environ.get("DAI2DAI_CACHE", "~/.cache/dai2dai"))


def requirements(root):
    path = os.path.join(root, "requirements.txt")
    if not os.path.exists(path):
        return []
    reqs = []
    with open(path) as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if line and not line.lower().replace("_", "-").startswith("depthai"):
                reqs.append(line)
    return reqs


def depsLayer(root):
    reqs = requirements(root)
    if not reqs:
        return None
    key = hashlib.sha256(("\n".join(reqs) + "|cp%s|aarch64" % DEVICE_PYTHON).encode()).hexdigest()[:12]
    name = "deps-" + key

    def buildLayer():
        base = os.path.join(CACHE, "deps", key)
        tarPath = base + ".tar.gz"
        if os.path.exists(tarPath):
            return tarPath
        wheels = os.path.join(base, "wheels")
        site = os.path.join(base, "site")
        shutil.rmtree(base, ignore_errors=True)
        os.makedirs(wheels)
        cmd = [sys.executable, "-m", "pip", "download", "-q", "--only-binary=:all:", "--python-version", DEVICE_PYTHON,
               "--implementation", "cp", "-d", wheels]
        for p in DEVICE_PLATFORMS:
            cmd += ["--platform", p]
        result = subprocess.run(cmd + reqs, capture_output=True, text=True)
        if result.returncode != 0:
            raise RuntimeError("dai2dai: cannot resolve %s for the device: %s" % (reqs, result.stderr[-2000:]))
        names = []
        for wheel in sorted(glob.glob(os.path.join(wheels, "*.whl"))):
            zipfile.ZipFile(wheel).extractall(site)
            names.append(os.path.basename(wheel))
        with tarfile.open(tarPath + ".tmp", "w:gz") as tar:
            tar.add(site, arcname=".")
        os.rename(tarPath + ".tmp", tarPath)
        log("Python dependencies for the device: %s" % ", ".join(names))
        return tarPath

    return name, buildLayer
