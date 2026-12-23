"""Starting dai-serve on a launched device, chosen with DAI2DAI_LAUNCHER:
  gate   (default) the device's gate starts dai-serve as an app session from layers: the device build
         of depthai (depthai-python and its libraries, see runtimeDir), the dai2dai package and the
         app's Python dependencies, each uploaded only when the gate does not have it yet
  adb    run dai-serve natively on an OAK4 over adb, without gate support (HIL testbeds)
  local  run dai-serve as a local process (tests on one machine)
"""

import hashlib
import json
import os
import re
import signal
import subprocess
import sys
import tarfile
import threading
import time
import urllib.error
import urllib.request

import depthai as dai

from .runtime import log

DEVICE_BASE = "/data/dai2dai"
GATE_PORT = 11492
GATE_APPS_DIR = "/data/depthai-gate/apps/work/dai2dai"
GATE_LAYERS_DIR = "/data/depthai-gate/apps/layers"
RUNTIME_LEAVE_OUT = ("depthai-camera-benchmark", "fwp.tar.xz", "dbglogs")
CACHE = os.path.expanduser(os.environ.get("DAI2DAI_CACHE", "~/.cache/dai2dai"))
_buildLock = threading.Lock()


def getLauncher():
    kind = os.environ.get("DAI2DAI_LAUNCHER", "gate")
    if kind == "gate":
        return GateLauncher()
    if kind == "adb":
        return AdbLauncher()
    if kind == "local":
        return LocalLauncher()
    raise RuntimeError("dai2dai POC: unknown DAI2DAI_LAUNCHER %r (gate, adb or local)" % kind)


def runtimeDir():
    """The device build of depthai, as device/rvc4 packs it: depthai-python, the libraries it loads and run.sh."""
    path = os.environ.get("DAI2DAI_DEVICE_RUNTIME")
    if not path and os.path.basename(sys.executable) == "depthai-python":
        path = os.path.dirname(os.path.realpath(sys.executable))  # The master runs on a device: its own build
    if not path or not os.path.isfile(os.path.join(path, "depthai-python")):
        raise RuntimeError("dai2dai: set DAI2DAI_DEVICE_RUNTIME to the folder with the device build of depthai %s "
                           "(depthai-python, run.sh)" % dai.__version__)
    return path


def runtimeFiles(root):  # Without what a run leaves in the folder: dbglogs, *.log, core files, .depthai-udo-*
    files = []
    for folder, dirs, names in os.walk(root):
        dirs[:] = sorted(d for d in dirs
                         if not d.startswith((".", "__pycache__")) and os.path.relpath(os.path.join(folder, d), root) not in RUNTIME_LEAVE_OUT)
        for name in sorted(names):
            path = os.path.join(folder, name)
            rel = os.path.relpath(path, root)
            if os.path.islink(path) or name.startswith((".", "core.")) or name.endswith((".py", ".log")) or rel in RUNTIME_LEAVE_OUT:
                continue
            files.append(rel)
    return files


def runtimeLayer():
    root = runtimeDir()
    files = runtimeFiles(root)
    digest = hashlib.sha256()
    for rel in files:
        digest.update(rel.encode() + b"\0")
        with open(os.path.join(root, rel), "rb") as f:
            for block in iter(lambda: f.read(1 << 20), b""):
                digest.update(block)
    name = "depthai-%s-rvc4-%s" % (dai.__version__, digest.hexdigest()[:12])

    def buildLayer():
        tarPath = os.path.join(CACHE, "runtime", name + ".tar.gz")
        if not os.path.exists(tarPath):
            os.makedirs(os.path.dirname(tarPath), exist_ok=True)
            with tarfile.open(tarPath + ".tmp", "w:gz", compresslevel=1) as tar:
                for rel in files:
                    tar.add(os.path.join(root, rel), arcname=rel)
            os.rename(tarPath + ".tmp", tarPath)
        return tarPath

    return name, buildLayer


def serveArgv(runtimeFolder, port, appsDir):
    return ["sh", runtimeFolder + "/run.sh", "depthai-python", "-u", "-m", "dai2dai.serve", "--port", str(port), "--once",
            "--apps", appsDir]


def packageLayer():
    name = "dai2dai-%s" % packageHash()

    def buildLayer():
        tarPath = os.path.join(CACHE, "package", name + ".tar.gz")
        if not os.path.exists(tarPath):
            os.makedirs(os.path.dirname(tarPath), exist_ok=True)
            with tarfile.open(tarPath + ".tmp", "w:gz") as tar:
                tar.add(packageDir(), arcname="dai2dai", filter=lambda t: None if "__pycache__" in t.name else t)
            os.rename(tarPath + ".tmp", tarPath)
        return tarPath

    return name, buildLayer


class GateLauncher:
    def _call(self, method, url, body=None, data=None, size=None, timeout=60):
        headers = {}
        if body is not None:
            data = json.dumps(body).encode()
            headers["Content-Type"] = "application/json"
        if size is not None:
            headers["Content-Length"] = str(size)
            headers["Content-Type"] = "application/x-tar"
        request = urllib.request.Request(url, data=data, method=method, headers=headers)
        try:
            with urllib.request.urlopen(request, timeout=timeout) as response:
                return json.loads(response.read() or b"{}")
        except urllib.error.HTTPError as e:
            raise RuntimeError("gate %s %s: HTTP %d %s" % (method, url, e.code, e.read()[:500].decode(errors="replace"))) from e

    def launch(self, dev, extraLayers=()):
        base = "http://%s:%d/api/v1" % (dev.host, GATE_PORT)
        try:
            have = set(self._call("GET", base + "/apps/layers")["layers"])
        except RuntimeError as e:
            raise RuntimeError("%s: the gate has no app sessions (%s); deploy the dai2dai gate" % (dev.host, e)) from e
        runtime = runtimeLayer()
        layers = [runtime, packageLayer()] + [l for l in extraLayers if l]
        for name, buildLayer in layers:
            if name in have:
                continue
            with _buildLock:
                path = buildLayer()
            size = os.path.getsize(path)
            t0 = time.monotonic()
            with open(path, "rb") as f:
                self._call("PUT", "%s/apps/layers/%s" % (base, name), data=f, size=size, timeout=900)
            log("%s: uploaded layer %s (%.1f MB in %.1f s)" % (dev.host, name, size / 1e6, time.monotonic() - t0))
        argv = serveArgv("%s/%s" % (GATE_LAYERS_DIR, runtime[0]), dev.port, GATE_APPS_DIR) + ["--accept-timeout", "60"]
        session = self._call("POST", base + "/apps/sessions",
                             body={"name": "dai2dai", "layers": [n for n, _ in layers], "argv": argv, "env": {"DAI2DAI_ROLE": "device"}})
        log("%s: gate started dai-serve (app session %s, pid %s, layers %s)"
            % (dev.host, session["id"], session["pid"], ", ".join(n for n, _ in layers)))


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

    def launch(self, dev, extraLayers=()):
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

    def launch(self, dev, extraLayers=()):
        serial = self.serialFor(dev.host)
        runtime, buildRuntime = runtimeLayer()
        rt = "%s/runtime/%s" % (DEVICE_BASE, runtime)
        if "present" not in self._sh(serial, "test -f %s/depthai-python && echo present" % rt).stdout:
            log("%s: uploading the depthai runtime %s" % (dev.host, runtime))
            with _buildLock:
                tarPath = buildRuntime()
            self._sh(serial, "rm -rf %s && mkdir -p %s" % (rt, rt))
            self._run(["-s", serial, "push", tarPath, rt + ".tar.gz"], timeout=900)
            self._sh(serial, "tar -xzf %s.tar.gz -C %s && rm %s.tar.gz" % (rt, rt, rt), timeout=300)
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
        cmd = "mkdir -p {base} && cd {base} && PYTHONPATH={rt}/pkg DAI2DAI_ROLE=device nohup {argv} --pidfile {pid} > {base}/serve-{port}.log 2>&1 < /dev/null &".format(
            base=DEVICE_BASE, rt=rt, port=dev.port, pid=pid, argv=" ".join(serveArgv(rt, dev.port, DEVICE_BASE + "/apps")))
        self._sh(serial, cmd)
        log("%s: launched dai-serve over adb %s (gate stand-in)" % (dev.host, serial))
