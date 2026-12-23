"""Group deployment through the gates (a stand-in for Hub): upload the app folder as a layer to every device's
gate, start the same script on each as an app session, wait, and print each device's log.

python tests/gate_group.py <app folder> <ip,ip,...> [seconds]
"""

import json
import os
import sys
import tarfile
import time
import urllib.request

from dai2dai import deps, launch, sync

GATE_LAYERS = "/data/depthai-gate/apps/layers"


def call(method, url, body=None, path=None):
    headers, data = {}, None
    if body is not None:
        data, headers["Content-Type"] = json.dumps(body).encode(), "application/json"
    if path is not None:
        data = open(path, "rb")
        headers["Content-Length"] = str(os.path.getsize(path))
    with urllib.request.urlopen(urllib.request.Request(url, data=data, method=method, headers=headers), timeout=900) as r:
        return json.loads(r.read() or b"{}")


def appLayer(root):
    files = sync.manifest(root)
    name = "app-" + sync.digest(files)
    path = os.path.join(launch.CACHE, "apps", name + ".tar.gz")
    if not os.path.exists(path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with tarfile.open(path, "w:gz") as tar:
            for rel in files:
                tar.add(os.path.join(root, rel), arcname=rel)
    return name, lambda: path


def main():
    root = os.path.abspath(sys.argv[1])
    ips = sys.argv[2].split(",")
    seconds = sys.argv[3] if len(sys.argv) > 3 else "10"
    script = "app.py"
    runtime = launch.runtimeLayer()
    layers = [runtime, launch.packageLayer()]
    extra = deps.depsLayer(root)
    if extra:
        layers.append(extra)
    layers.append(appLayer(root))
    sessions = {}
    for ip in reversed(ips):
        base = "http://%s:11492/api/v1/apps" % ip
        have = set(call("GET", base + "/layers")["layers"])
        for name, build in layers:
            if name not in have:
                t0 = time.monotonic()
                call("PUT", "%s/layers/%s" % (base, name), path=build())
                print("%s: uploaded layer %s in %.1f s" % (ip, name, time.monotonic() - t0), flush=True)
        appName = layers[-1][0]
        session = call("POST", base + "/sessions", body={
            "name": "group " + appName, "layers": [n for n, _ in layers],
            "argv": ["sh", "%s/%s/run.sh" % (GATE_LAYERS, runtime[0]), "depthai-python", "-u", "%s/%s/%s" % (GATE_LAYERS, appName, script)],
            "env": {"DAI2DAI_DEVICES": ",".join(ips), "APP_SECONDS": seconds}})
        sessions[ip] = session["id"]
        print("%s: gate started %s as app session %s" % (ip, script, session["id"]), flush=True)
    time.sleep(float(seconds) + 12)
    for ip in ips:
        info = call("GET", "http://%s:11492/api/v1/apps/sessions/%s" % (ip, sessions[ip]))
        lines = [l for l in info["log"].splitlines() if "USB protocol" not in l and not l.startswith("pairs ")]
        print("--- %s (%s, return code %s)" % (ip, info["state"], info["returncode"]))
        print("\n".join(lines[-8:]))


if __name__ == "__main__":
    main()
