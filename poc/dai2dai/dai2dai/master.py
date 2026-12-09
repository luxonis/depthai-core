"""The master's side of the collective start(): launch or wait, check builds, sync, plan, build, start, watch."""

import threading
import time

import depthai as dai

from . import deps, launch, native, sync
from .data import Connector
from .protocol import PING_INTERVAL_S, PING_TIMEOUT_S, PROTOCOL_VERSION, Channel, ChannelClosed, connectRetry
from .runtime import LocalBuild, log


def _parallel(items, fn):
    results = {}
    errors = {}

    def work(item):
        try:
            results[item.name] = fn(item)
        except Exception as e:
            errors[item.name] = e

    threads = [threading.Thread(target=work, args=(item,), daemon=True) for item in items]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    if errors:
        name, err = sorted(errors.items())[0]
        raise RuntimeError("dai2dai: %s: %s" % (name, err)) from err
    return results


class MasterSession:
    def __init__(self, pipeline):
        self.p = pipeline
        self.running = False
        self.stopReason = None
        self.channels = {}
        self.build = None
        self._lock = threading.Lock()
        self._lastPong = {}

    def start(self):
        p = self.p
        t0 = time.monotonic()
        deadline = t0 + p._timeout
        root = sync.appRoot()
        native.build(root)
        files = sync.manifest(root)
        digest = sync.digest(files)
        key = sync.appKey(root)
        log("app folder %s: %d files, %.1f KB, build %s, depthai %s"
            % (root, len(files), sync.totalSize(files) / 1024, digest, dai.__version__))
        devices = [d for d in p.getDevices() if d.name != p._master]
        launched = [d for d in devices if d.mode == "launch"]
        if launched:
            launcher = launch.getLauncher()
            depsLayer = deps.depsLayer(root)
            _parallel(launched, lambda d: launcher.launch(d, [depsLayer] if depsLayer else []))

        def prepare(d):
            sock = connectRetry(d.host, d.port, deadline)
            ch = Channel(sock, d.name)
            ch.send({"t": "hello", "proto": PROTOCOL_VERSION, "depthai": dai.__version__,
                     "you": d.name, "master": p._master, "appKey": key})
            h = ch.expect("hello", timeout=30)
            if h["depthai"] != dai.__version__ or h["proto"] != PROTOCOL_VERSION:
                ch.close()
                raise RuntimeError("runs depthai %s (protocol %s), this process runs %s (protocol %d)"
                                   % (h["depthai"], h["proto"], dai.__version__, PROTOCOL_VERSION))
            if h["role"] == "group":
                if h["digest"] != digest:
                    ch.close()
                    raise RuntimeError("runs app build %s, this process is build %s: redeploy the app" % (h["digest"], digest))
                if h["pipelineHash"] != p._g.hash():
                    ch.close()
                    raise RuntimeError("built a different pipeline (%s, here %s)" % (h["pipelineHash"], p._g.hash()))
                info = "runs the app itself and built the same pipeline (%s)" % h["pipelineHash"]
            else:
                changed, sent = sync.send(ch, root, files)
                synced = ch.expect("synced", timeout=120)
                if synced["digest"] != digest:
                    ch.close()
                    raise RuntimeError("app folder sync ended at build %s, expected %s" % (synced["digest"], digest))
                info = "dai-serve (%s), app folder synced: %d changed files, %.1f KB sent" % (d.mode, changed, sent / 1024)
            return ch, h["role"], info

        prepared = {}
        try:
            prepared = _parallel(devices, prepare)
            peers = {d.name: [d.host, d.port] for d in devices}
            for d in devices:
                ch, role, _ = prepared[d.name]
                ch.send({"t": "plan", "ops": p._g.ops if role == "serve" else None, "peers": peers})
            self.build = LocalBuild(p._g, p._master, p._master,
                                    Connector(p._master, p._master, {k: tuple(v) for k, v in peers.items()}, None),
                                    self._localFailure)
            self.build.build()
            summaries = _parallel(devices, lambda d: prepared[d.name][0].expect("built", timeout=120)["summary"])
            for d in devices:
                prepared[d.name][0].send({"t": "start"})
            _parallel(devices, lambda d: prepared[d.name][0].expect("started", timeout=120))
            self.build.start()
        except Exception:
            for ch, _, _ in prepared.values():
                try:
                    ch.send({"t": "error", "msg": "start aborted by the master"})
                except ChannelClosed:
                    pass
                ch.close()
            if self.build is not None:
                self.build.stop()
            raise
        for opid, proxy in p._queues.items():
            proxy._bind(self.build.queues[opid])
        self.channels = {name: entry[0] for name, entry in prepared.items()}
        now = time.monotonic()
        self._lastPong = {name: now for name in self.channels}
        self.running = True
        log("%s (master): %d nodes, %d output/input queues" % (p._master, p._g.nodeCount(p._master), len(p._queues)))
        for d in devices:
            s = summaries[d.name]
            log("%s: %s; %d nodes, %d streams out, %d in"
                % (d.name, prepared[d.name][2], s["nodes"], len(s["senders"]), len(s["receivers"])))
        log("collective start: %d devices running after %.1f s" % (len(devices), time.monotonic() - t0))
        for name, ch in self.channels.items():
            threading.Thread(target=self._reader, args=(name, ch), daemon=True).start()
        threading.Thread(target=self._pinger, daemon=True).start()
        threading.Thread(target=self._watchLocal, daemon=True).start()

    def _localFailure(self, msg):
        self.stopAll("on the master: %s" % msg)

    def _reader(self, name, ch):
        while self.running:
            try:
                msg = ch.recv(timeout=0.5)
            except TimeoutError:
                if time.monotonic() - self._lastPong[name] > PING_TIMEOUT_S:
                    self.stopAll("%s stopped answering" % name)
                    return
                continue
            except ChannelClosed as e:
                self.stopAll("%s disconnected (%s)" % (name, e))
                return
            if msg["t"] == "pong":
                self._lastPong[name] = time.monotonic()
            elif msg["t"] == "error":
                self.stopAll(msg["msg"])
                return

    def _pinger(self):
        while self.running:
            for name, ch in list(self.channels.items()):
                try:
                    ch.send({"t": "ping"})
                except ChannelClosed as e:
                    self.stopAll("%s disconnected (%s)" % (name, e))
                    return
            time.sleep(PING_INTERVAL_S)

    def _watchLocal(self):
        while self.running:
            if not self.build.isRunning():
                self.stopAll("the pipeline stopped on the master")
                return
            time.sleep(0.2)

    def stopAll(self, reason):
        with self._lock:
            if not self.running:
                return
            self.running = False
            self.stopReason = reason
        log("stopping every device: %s" % reason)
        for ch in self.channels.values():
            try:
                ch.send({"t": "stop", "reason": reason})
            except ChannelClosed:
                pass
            ch.close()
        self.build.stop()
        for direction, key, count, size in self.build.streamStats():
            log("%s: %s %s: %d messages, %.1f MB" % (self.p._master, direction, key, count, size / 1e6))
