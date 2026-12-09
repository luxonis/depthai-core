"""The app folder: which files belong to the app, its digest, and the delta sync to a launched device."""

import base64
import fnmatch
import hashlib
import json
import os
import shutil
import socket
import sys

import depthai as dai

EXCLUDED_DIRS = {".git", "__pycache__", ".venv", "venv", ".mypy_cache", ".ruff_cache", ".idea", ".vscode", ".pytest_cache", ".dai2dai-build"}
EXCLUDED_SUFFIXES = (".pyc", ".oakapp")
SIZE_LIMIT = 50 * 1024 * 1024


def appRoot():
    main = sys.modules.get("__main__")
    entry = getattr(main, "__file__", None)
    start = os.path.dirname(os.path.abspath(entry)) if entry else os.getcwd()
    probe = start
    while True:
        if os.path.exists(os.path.join(probe, "oakapp.toml")):
            return probe
        parent = os.path.dirname(probe)
        if parent == probe:
            return start
        probe = parent


def _ignorePatterns(root):
    path = os.path.join(root, ".oakappignore")
    if not os.path.exists(path):
        return []
    with open(path) as f:
        return [line.strip() for line in f if line.strip() and not line.startswith("#")]


def _ignored(rel, patterns):
    return any(fnmatch.fnmatch(rel, p) or fnmatch.fnmatch(os.path.basename(rel), p) for p in patterns)


def manifest(root, limit=SIZE_LIMIT):
    patterns = _ignorePatterns(root)
    files = {}
    total = 0
    for dirpath, dirnames, filenames in os.walk(root):
        relDir = os.path.relpath(dirpath, root)
        dirnames[:] = sorted(
            d for d in dirnames if d not in EXCLUDED_DIRS and not _ignored(os.path.normpath(os.path.join(relDir, d)), patterns)
        )
        for name in sorted(filenames):
            rel = os.path.normpath(os.path.join(relDir, name))
            if name.endswith(EXCLUDED_SUFFIXES) or _ignored(rel, patterns):
                continue
            path = os.path.join(dirpath, name)
            with open(path, "rb") as f:
                data = f.read()
            files[rel] = [len(data), hashlib.sha256(data).hexdigest()]
            total += len(data)
            if limit and total > limit:
                raise RuntimeError(
                    "dai2dai: the app folder %s is over %d MB. Add an oakapp.toml to the app's own folder, "
                    "or list what to leave out in .oakappignore." % (root, limit // (1024 * 1024))
                )
    return files


def digest(files):
    data = json.dumps(sorted(files.items()), separators=(",", ":")) + dai.__version__
    return hashlib.sha256(data.encode()).hexdigest()[:12]


def totalSize(files):
    return sum(size for size, _ in files.values())


def appKey(root):
    return hashlib.sha256(("%s:%s" % (socket.gethostname(), root)).encode()).hexdigest()[:12]


def send(ch, root, files):
    ch.send({"t": "manifest", "files": files})
    need = ch.expect("need", timeout=60)["paths"]
    sent = 0
    for rel in need:
        with open(os.path.join(root, rel), "rb") as f:
            data = f.read()
        sent += len(data)
        ch.send({"t": "file", "path": rel, "data": base64.b64encode(data).decode()})
    ch.send({"t": "files_done"})
    return len(need), sent


def receive(ch, appsDir, key):
    target = os.path.join(appsDir, key)
    os.makedirs(target, exist_ok=True)
    wanted = ch.expect("manifest", timeout=60)["files"]
    local = manifest(target, limit=0)
    need = [rel for rel, entry in wanted.items() if local.get(rel) != entry]
    ch.send({"t": "need", "paths": need})
    while True:
        msg = ch.recv(timeout=60)
        if msg["t"] == "files_done":
            break
        if msg["t"] != "file":
            raise RuntimeError("dai2dai: unexpected %s during sync" % msg["t"])
        path = os.path.join(target, msg["path"])
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, "wb") as f:
            f.write(base64.b64decode(msg["data"]))
    for rel in set(local) - set(wanted):
        os.remove(os.path.join(target, rel))
    for dirpath, dirnames, filenames in sorted(os.walk(target, topdown=False), reverse=False):
        if dirpath != target and not dirnames and not filenames:
            shutil.rmtree(dirpath, ignore_errors=True)
    final = manifest(target, limit=0)
    ch.send({"t": "synced", "digest": digest(final), "received": len(need)})
    return target
