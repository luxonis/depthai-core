"""Builds one participant's share of the graph as a real depthai pipeline, plus the bridges to the others."""

import os
import threading
import time

import depthai as dai

from .encode import decode, refsIn, resolveClass
from .graph import streamKey
from .wire import recvMessage, sendMessage


def log(msg):
    now = time.time()
    print("[dai2dai %s.%03d] %s" % (time.strftime("%H:%M:%S", time.localtime(now)), int(now * 1000) % 1000, msg), flush=True)


class BridgeContext:
    def __init__(self, build, key, producer, consumer):
        self.build = build
        self.key = key
        self.producer = producer
        self.consumer = consumer
        self.messages = 0
        self.bytes = 0

    def stopping(self):
        return self.build.stopping

    def open(self, isAlive):
        sock = self.build.connector.open(self.key, self.producer, self.consumer, isAlive)
        self.build.register(sock)
        return sock

    def fail(self, msg):
        if not self.build.stopping:
            self.build.onFailure(msg)


class Sender(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.inp = self.createInput()
        self.inp.setBlocking(False)
        self.inp.setMaxSize(4)
        self.d2d = None

    def run(self):
        ctx = self.d2d
        alive = lambda: self.isRunning() and not ctx.stopping()
        try:
            sock = ctx.open(alive)
        except Exception as e:
            ctx.fail("stream %s: %s" % (ctx.key, e))
            return
        while alive():
            try:
                msg = self.inp.get()
            except Exception:
                break
            try:
                ctx.bytes += sendMessage(sock, msg)
                ctx.messages += 1
            except Exception as e:
                ctx.fail("stream %s to %s: %s" % (ctx.key, ctx.consumer, e))
                break


class Receiver(dai.node.ThreadedHostNode):
    def __init__(self):
        super().__init__()
        self.out = self.createOutput()
        self.d2d = None

    def run(self):
        ctx = self.d2d
        alive = lambda: self.isRunning() and not ctx.stopping()
        try:
            sock = ctx.open(alive)
        except Exception as e:
            ctx.fail("stream %s: %s" % (ctx.key, e))
            return
        while alive():
            try:
                msg, size = recvMessage(sock)
            except Exception as e:
                ctx.fail("stream %s from %s: %s" % (ctx.key, ctx.producer, e))
                break
            ctx.bytes += size
            ctx.messages += 1
            self.out.send(msg)


def isHostClass(cls):
    return isinstance(cls, type) and issubclass(cls, dai.node.ThreadedHostNode)


class LocalBuild:
    def __init__(self, graph, me, master, connector, onFailure):
        self.g = graph
        self.me = me
        self.master = master
        self.connector = connector
        self.onFailure = onFailure
        self.real = None
        self.objs = {}
        self.queues = {}
        self.senders = {}
        self.receivers = {}
        self.stopping = False
        self._sockets = []
        self._lock = threading.Lock()

    def register(self, sock):
        with self._lock:
            self._sockets.append(sock)
            if self.stopping:
                sock.close()

    def build(self):
        mine = [op for op in self.g.ops if op["k"] == "create" and op["owner"] == self.me]
        needDevice = any(not isHostClass(resolveClass(op["cls"])) for op in mine)
        if needDevice:
            os.environ.setdefault("DEPTHAI_DEVICE_NAME_LIST", "127.0.0.1")
            self.real = dai.Pipeline()
        else:
            self.real = dai.Pipeline(False)
        for op in self.g.ops:
            getattr(self, "_op_" + op["k"])(op)

    def summary(self):
        return {
            "nodes": self.g.nodeCount(self.me),
            "senders": sorted(k for k in self.senders),
            "receivers": sorted(k for k in self.receivers),
        }

    def start(self):
        self.real.start()

    def isRunning(self):
        return self.real is not None and self.real.isRunning()

    def stop(self):
        self.stopping = True
        with self._lock:
            for sock in self._sockets:
                try:
                    sock.close()
                except OSError:
                    pass
        if self.real is None:
            return
        device = None
        try:
            device = self.real.getDefaultDevice()
        except Exception:
            pass
        try:
            self.real.stop()
        except Exception as e:
            log("%s: pipeline stop: %s" % (self.me, e))
        if device is not None:
            try:
                device.close()
            except Exception:
                pass

    def streamStats(self):
        rows = []
        for key, node in sorted(self.senders.items()):
            rows.append(("send", key, node.d2d.messages, node.d2d.bytes))
        for key, node in sorted(self.receivers.items()):
            rows.append(("recv", key, node.d2d.messages, node.d2d.bytes))
        return rows

    def _resolve(self, rid):
        kind = rid[0]
        if kind == "n":
            return self.objs[("n", rid[1])]
        if kind == "o":
            return self.objs[("o", rid[1])]
        if kind == "a":
            return getattr(self._resolve(rid[1]), rid[2])
        raise ValueError("dai2dai: cannot resolve %r" % (rid,))

    def _argRef(self, rid):
        producer = self.g.owner(rid)
        if producer == self.me:
            return self._resolve(rid)
        return self._receiverOut(rid, producer)

    def _sender(self, rid, consumer, link=True):
        key = streamKey(rid, consumer)
        node = self.senders.get(key)
        if node is None:
            node = self.real.create(Sender)
            node.d2d = BridgeContext(self, key, self.me, consumer)
            if link:
                self._resolve(rid).link(node.inp)
            self.senders[key] = node
        return node

    def _receiverOut(self, rid, producer):
        key = streamKey(rid, self.me)
        node = self.receivers.get(key)
        if node is None:
            node = self.real.create(Receiver)
            node.d2d = BridgeContext(self, key, producer, self.me)
            self.receivers[key] = node
        return node.out

    def _op_create(self, op):
        if op["owner"] == self.me:
            self.objs[("n", op["node"])] = self.real.create(resolveClass(op["cls"]))

    def _op_call(self, op):
        if op["owner"] == self.me:
            target = self._resolve(op["target"])
            args = decode(op["args"], self._argRef)
            kwargs = decode(op["kw"], self._argRef)
            self.objs[("o", op["id"])] = getattr(target, op["m"])(*args, **kwargs)
            return
        for rid in list(refsIn(op["args"])) + list(refsIn(op["kw"])):
            if self.g.owner(rid) == self.me:
                self._sender(rid, op["owner"])

    def _op_set(self, op):
        if op["owner"] == self.me:
            setattr(self._resolve(op["target"]), op["name"], decode(op["value"], self._argRef))

    def _op_link(self, op):
        producer = self.g.owner(op["out"])
        consumer = self.g.owner(op["in"])
        if producer == self.me and consumer == self.me:
            self._resolve(op["out"]).link(self._resolve(op["in"]))
        elif producer == self.me:
            self._sender(op["out"], consumer)
        elif consumer == self.me:
            self._receiverOut(op["out"], producer).link(self._resolve(op["in"]))

    def _op_outq(self, op):
        producer = self.g.owner(op["out"])
        if self.me == self.master:
            source = self._resolve(op["out"]) if producer == self.me else self._receiverOut(op["out"], producer)
            self.queues[op["id"]] = source.createOutputQueue(*decode(op["args"], None), **decode(op["kw"], None))
        elif producer == self.me:
            self._sender(op["out"], self.master)

    def _op_inq(self, op):
        consumer = self.g.owner(op["in"])
        queueRid = ["q", op["id"]]
        if self.me == self.master:
            if consumer == self.me:
                target = self._resolve(op["in"])
            else:
                target = self._sender(queueRid, consumer, link=False).inp
            self.queues[op["id"]] = target.createInputQueue(*decode(op["args"], None), **decode(op["kw"], None))
        elif consumer == self.me:
            self._receiverOut(queueRid, self.master).link(self._resolve(op["in"]))
