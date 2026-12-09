"""A device's side of a session: answer the master, build its share, run it until the session ends.

Two roles:
  serve  the device runs dai-serve; it receives the app folder and the graph from the master
  group  the device runs the app's script itself; it built the graph and only proves it matches
"""

import os
import socket
import sys
import threading
import time
import traceback

import depthai as dai

from . import sync
from .data import Connector, DataServer
from .graph import Graph
from .protocol import PING_TIMEOUT_S, PROTOCOL_VERSION, Channel, ChannelClosed
from .runtime import LocalBuild, log


class Participant:
    def __init__(self, port, role, graph=None, appRoot=None, appsDir=None):
        self.port = port
        self.role = role
        self.graph = graph
        self.appRoot = appRoot
        self.appsDir = appsDir
        self.data = DataServer(port + 1)
        self.listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.listener.bind(("0.0.0.0", port))
        self.listener.listen(4)

    def close(self):
        self.listener.close()
        self.data.close()

    def acceptMaster(self, timeout=None):
        self.listener.settimeout(timeout)
        try:
            conn, addr = self.listener.accept()
        except socket.timeout as e:
            raise TimeoutError("dai2dai: no master connected to port %d" % self.port) from e
        return Channel(conn, "master %s" % addr[0])

    def runSession(self, ch):
        hello = ch.expect("hello", timeout=30)
        log("master %s connected" % hello["master"])
        me = hello["you"]
        master = hello["master"]
        reply = {"t": "hello", "proto": PROTOCOL_VERSION, "depthai": dai.__version__, "role": self.role}
        if self.role == "group":
            reply["digest"] = sync.digest(sync.manifest(self.appRoot))
            reply["pipelineHash"] = self.graph.hash()
        ch.send(reply)
        if hello.get("proto") != PROTOCOL_VERSION or hello.get("depthai") != dai.__version__:
            log("%s: refusing master with depthai %s, protocol %s" % (me, hello.get("depthai"), hello.get("proto")))
            ch.close()
            return
        if self.role == "serve":
            appDir = sync.receive(ch, self.appsDir, hello["appKey"])
            if appDir not in sys.path:
                sys.path.insert(0, appDir)
            os.chdir(appDir)
        plan = ch.recv(timeout=120)
        if plan.get("t") != "plan":
            log("%s: session ended before the plan (%s)" % (me, plan.get("msg") or plan.get("t")))
            ch.close()
            return
        graph = Graph.fromOps(plan["ops"]) if self.role == "serve" else self.graph
        peers = {name: tuple(addr) for name, addr in plan["peers"].items()}
        failure = []
        failed = threading.Event()

        def onFailure(msg):
            if not failed.is_set():
                failure.append(msg)
                failed.set()

        build = LocalBuild(graph, me, master, Connector(me, master, peers, self.data), onFailure)
        try:
            try:
                log("%s: building %d nodes" % (me, graph.nodeCount(me)))
                build.build()
                log("%s: built" % me)
            except Exception as e:
                traceback.print_exc()
                ch.send({"t": "error", "msg": "build failed on %s: %s" % (me, e)})
                return
            ch.send({"t": "built", "summary": build.summary()})
            ch.expect("start", timeout=120)
            build.start()
            ch.send({"t": "started"})
            log("%s: running %d nodes (%s)" % (me, graph.nodeCount(me), self.role))
            self._runUntilStopped(ch, me, build, failed, failure)
        except (ChannelClosed, TimeoutError, RuntimeError) as e:
            log("%s: session ended: %s" % (me, e))
        finally:
            build.stop()
            for direction, key, count, size in build.streamStats():
                log("%s: %s %s: %d messages, %.1f MB" % (me, direction, key, count, size / 1e6))
            self.data.reset()
            ch.close()

    def _runUntilStopped(self, ch, me, build, failed, failure):
        lastPing = time.monotonic()
        while True:
            if failed.is_set():
                ch.send({"t": "error", "msg": "%s: %s" % (me, failure[0])})
                return
            if not build.isRunning():
                ch.send({"t": "error", "msg": "the pipeline stopped on %s" % me})
                return
            try:
                msg = ch.recv(timeout=0.2)
            except TimeoutError:
                if time.monotonic() - lastPing > PING_TIMEOUT_S:
                    log("%s: the master stopped answering" % me)
                    return
                continue
            if msg["t"] == "ping":
                lastPing = time.monotonic()
                ch.send({"t": "pong"})
            elif msg["t"] == "stop":
                log("%s: stopped by the master: %s" % (me, msg.get("reason")))
                return


def serveLoop(port, appsDir, once, acceptTimeout=None):
    os.makedirs(appsDir, exist_ok=True)
    participant = Participant(port, "serve", appsDir=appsDir)
    log("dai-serve %s listening on port %d" % (dai.__version__, port))
    try:
        while True:
            try:
                ch = participant.acceptMaster(timeout=acceptTimeout)
            except TimeoutError as e:
                log("%s; exiting" % e)
                return
            try:
                participant.runSession(ch)
            except Exception:
                traceback.print_exc()
            if once:
                return
    finally:
        participant.close()


def runGroupMember(pipeline, port, timeout):
    participant = Participant(port, "group", graph=pipeline._g, appRoot=sync.appRoot())
    log("%s: group member, waiting for the master %s on port %d" % (pipeline._self, pipeline._master, port))
    try:
        ch = participant.acceptMaster(timeout=timeout)
        participant.runSession(ch)
    except (ChannelClosed, TimeoutError, RuntimeError) as e:
        log("%s: %s" % (pipeline._self, e))
    finally:
        participant.close()
