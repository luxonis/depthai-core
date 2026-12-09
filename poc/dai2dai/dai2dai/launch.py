"""Starting dai-serve on a launched device.

In the real design the gate does this: it starts the app container through oak-agent. The POC has
two stand-ins, chosen with DAI2DAI_LAUNCHER:
  adb    run dai-serve natively on an OAK4 over adb (HIL testbeds), uploading the depthai runtime
         once per version and the dai2dai package when it changed
  local  run dai-serve as a local process (tests on one machine)
"""

import hashlib
import os
import re
import signal
import subprocess
import sys
import threading
import time

import depthai as dai

from .runtime import log

DEVICE_BASE = "/data/dai2dai"


def getLauncher():
    kind = os.environ.get("DAI2DAI_LAUNCHER", "")
    if kind == "adb":
        return AdbLauncher()
    if kind == "local":
        return LocalLauncher()
    raise RuntimeError(
        "dai2dai POC: no launcher for launched devices. Set DAI2DAI_LAUNCHER=adb (gate stand-in) or local, "
        "or start dai2dai.serve on the device and use addDevice(..., wait=True)."
    )


def packageDir():
    return os.path.dirname(os.path.abspath(__file__))


def packageHash():
    h = hashlib.sha256()
    for name in sorted(os.listdir(packageDir())):
        if name.endswith(".py"):
            with open(os.path.join(packageDir(), name), "rb") as f:
                h.update(name.encode() + f.read())
    return h.hexdigest()[:12]


def _waitForExit(pidPath, timeout=10.0):
    try:
        with open(pidPath) as f:
            pid = int(f.read().strip())
    except (OSError, ValueError):
        return
    try:
        os.kill(pid, signal.SIGTERM)
    except OSError:
        return
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            os.kill(pid, 0)
        except OSError:
            return
        time.sleep(0.1)
    try:
        os.kill(pid, signal.SIGKILL)
    except OSError:
        pass


class LocalLauncher:
    def __init__(self):
        self.procs = []

    def launch(self, dev):
        env = dict(os.environ)
        env["PYTHONPATH"] = os.pathsep.join([os.path.dirname(packageDir()), env.get("PYTHONPATH", "")])
        env["DAI2DAI_ROLE"] = "device"
        appsDir = os.path.join(os.environ.get("DAI2DAI_LOCAL_APPS", "/tmp/dai2dai-apps"), str(dev.port))
        pidPath = "/tmp/dai2dai-serve-%d.pid" % dev.port
        _waitForExit(pidPath)
        cmd = [sys.executable, "-u", "-m", "dai2dai.serve", "--port", str(dev.port), "--once", "--apps", appsDir,
               "--pidfile", pidPath]
        logPath = "/tmp/dai2dai-serve-%d.log" % dev.port
        self.procs.append(subprocess.Popen(cmd, env=env, stdout=open(logPath, "w"), stderr=subprocess.STDOUT))
        log("launched local dai-serve for %s (log %s)" % (dev.name, logPath))


class AdbLauncher:
    def __init__(self):
        self.adb = os.environ.get("DAI2DAI_ADB", "adb")
        self.runtimeSite = os.environ.get("DAI2DAI_RUNTIME_SITE")
        self._serials = None
        self._lock = threading.Lock()

    def _run(self, args, timeout=120):
        return subprocess.run([self.adb] + args, capture_output=True, text=True, timeout=timeout)

    def _sh(self, serial, cmd, timeout=60):
        return self._run(["-s", serial, "shell", cmd], timeout)

    def serialFor(self, host):
        with self._lock:
            if self._serials is None:
                serials = {}
                out = self._run(["devices"]).stdout.splitlines()[1:]
                for line in out:
                    parts = line.split()
                    if len(parts) >= 2 and parts[1] == "device":
                        addrs = self._sh(parts[0], "ip -4 -o addr show").stdout
                        for ip in re.findall(r"inet (\d+\.\d+\.\d+\.\d+)/", addrs):
                            serials[ip] = parts[0]
                self._serials = serials
        if host not in self._serials:
            raise RuntimeError("no adb device has the address %s" % host)
        return self._serials[host]

    def launch(self, dev):
        serial = self.serialFor(dev.host)
        rt = "%s/runtime/%s" % (DEVICE_BASE, dai.__version__)
        check = "test -f %s/site/depthai.cpython-310-aarch64-linux-gnu.so && echo present" % rt
        if "present" not in self._sh(serial, check).stdout:
            if not self.runtimeSite:
                raise RuntimeError("%s has no depthai %s runtime and DAI2DAI_RUNTIME_SITE is not set" % (dev.host, dai.__version__))
            log("%s: uploading the depthai %s runtime (once per version)" % (dev.host, dai.__version__))
            self._sh(serial, "mkdir -p %s" % rt)
            self._run(["-s", serial, "push", self.runtimeSite, rt + "/"], timeout=900)
        pkg = packageHash()
        if pkg not in self._sh(serial, "cat %s/pkg/.hash 2>/dev/null" % rt).stdout:
            self._sh(serial, "rm -rf %s/pkg && mkdir -p %s/pkg" % (rt, rt))
            self._run(["-s", serial, "push", packageDir(), rt + "/pkg/"])
            self._sh(serial, "echo %s > %s/pkg/.hash" % (pkg, rt))
        pid = "%s/serve-%d.pid" % (DEVICE_BASE, dev.port)
        self._sh(serial, (
            "if test -f {p}; then P=$(cat {p}); kill $P 2>/dev/null; for i in $(seq 1 25); do kill -0 $P 2>/dev/null || break; sleep 0.2; done; "
            "kill -9 $P 2>/dev/null; rm -f {p}; fi"
        ).format(p=pid), timeout=30)
        cmd = (
            "mkdir -p {base} && cd {base} && PYTHONPATH={rt}/site:{rt}/pkg DEPTHAI_DEVICE_NAME_LIST=127.0.0.1 "
            "DAI2DAI_ROLE=device nohup python3 -u -m dai2dai.serve --port {port} --once --apps {base}/apps "
            "--pidfile {pid} > {base}/serve-{port}.log 2>&1 < /dev/null &"
        ).format(base=DEVICE_BASE, rt=rt, port=dev.port, pid=pid)
        self._sh(serial, cmd)
        log("%s: launched dai-serve over adb %s (gate stand-in)" % (dev.host, serial))
