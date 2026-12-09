"""C++ nodes: an incremental build of the app's cpp/ folder for the devices (aarch64) and for this machine.

The libraries land in lib/<arch>/ inside the app folder, so the folder sync ships only the ones that
changed. The aarch64 build uses the cross toolchain in toolchains/ (the real design would use a
depthai SDK image with the OS sysroot).
"""

import os
import platform
import subprocess
import time

from .runtime import log

DEVICE_ARCH = "aarch64"
TOOLCHAINS = {"aarch64": os.path.join(os.path.dirname(os.path.abspath(__file__)), "toolchains", "aarch64-linux-gnu.cmake")}


def _run(cmd):
    result = subprocess.run(cmd, capture_output=True, text=True)
    if result.returncode != 0:
        raise RuntimeError("dai2dai: C++ build failed: %s\n%s%s" % (" ".join(cmd), result.stdout[-4000:], result.stderr[-4000:]))
    return result.stdout


def _configured(buildDir, outDir):
    cache = os.path.join(buildDir, "CMakeCache.txt")
    if not os.path.exists(cache):
        return False
    with open(cache) as f:
        return any(line.strip().endswith("=" + outDir) and line.startswith("DAI2DAI_LIB_DIR") for line in f)


def build(root):
    root = os.path.abspath(root)
    source = os.path.join(root, "cpp")
    if not os.path.exists(os.path.join(source, "CMakeLists.txt")):
        return []
    host = platform.machine()
    results = []
    for arch in dict.fromkeys([DEVICE_ARCH, host]):
        buildDir = os.path.join(root, ".dai2dai-build", arch)
        outDir = os.path.join(root, "lib", arch)
        t0 = time.monotonic()
        if not _configured(buildDir, outDir):
            cmd = ["cmake", "-S", source, "-B", buildDir, "-G", "Ninja", "-DCMAKE_BUILD_TYPE=Release",
                   "-DDAI2DAI_LIB_DIR=" + outDir]
            if arch != host:
                cmd.append("-DCMAKE_TOOLCHAIN_FILE=" + TOOLCHAINS[arch])
            _run(cmd)
        out = _run(["cmake", "--build", buildDir])
        rebuilt = "no work to do" not in out
        results.append((arch, rebuilt, time.monotonic() - t0))
    log("C++ nodes: %s" % ", ".join("%s %s in %.1f s" % (arch, "rebuilt" if rebuilt else "up to date", seconds)
                                       for arch, rebuilt, seconds in results))
    return results
