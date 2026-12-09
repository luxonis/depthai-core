"""The user-facing API: a depthai-like Pipeline whose nodes can be placed on several depthai processes."""

import os
import re
import socket
import time

from .encode import classDesc, encode
from .graph import MASTER, Graph
from .protocol import DEFAULT_PORT

_IPV4 = re.compile(r"^\d+\.\d+\.\d+\.\d+$")


def runningOnDevice():
    return os.environ.get("DAI2DAI_ROLE") == "device"


def serve(port=DEFAULT_PORT, once=False, apps=None):
    from .participant import serveLoop

    os.environ.setdefault("DAI2DAI_ROLE", "device")
    serveLoop(port, apps or os.path.expanduser("~/.cache/dai2dai/apps"), once)


def _resolveAddress(ident):
    if ":" in ident:
        host, port = ident.rsplit(":", 1)
        return host, int(port)
    if _IPV4.match(ident) or "." in ident or ident == "localhost":
        return ident, DEFAULT_PORT
    import depthai as dai

    for info in dai.Device.getAllAvailableDevices():
        if info.deviceId == ident and _IPV4.match(info.name):
            return info.name, DEFAULT_PORT
    raise RuntimeError("dai2dai: no device with ID %s found on the network" % ident)


def _isLocalAddress(host):
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.bind((host, 0))
        return True
    except OSError:
        return False


class DeviceRef:
    def __init__(self, name, host, port, mode):
        self.name = name
        self.host = host
        self.port = port
        self.mode = mode

    def getDeviceId(self):
        return self.name

    def __repr__(self):
        return "DeviceRef(%s, %s:%d, %s)" % (self.name, self.host, self.port, self.mode)


class _Ref:
    __slots__ = ("_p", "_rid")

    def __init__(self, pipeline, rid):
        object.__setattr__(self, "_p", pipeline)
        object.__setattr__(self, "_rid", rid)

    def __getattr__(self, name):
        if name.startswith("__") and name.endswith("__"):
            raise AttributeError(name)
        if name == "link":
            return lambda other: self._p._recordLink(self, other)
        if name == "createOutputQueue":
            return lambda *a, **k: self._p._recordOutQ(self, a, k)
        if name == "createInputQueue":
            return lambda *a, **k: self._p._recordInQ(self, a, k)
        return _Ref(self._p, ["a", self._rid, name])

    def __setattr__(self, name, value):
        self._p._recordSet(self._rid, name, value)

    def __call__(self, *args, **kwargs):
        if self._rid[0] != "a":
            raise TypeError("dai2dai: %r is not callable" % (self._rid,))
        return self._p._recordCall(self._rid[1], self._rid[2], args, kwargs)


class NodeProxy(_Ref):
    __slots__ = ("_cls", "_device")

    def __init__(self, pipeline, rid, cls, device):
        super().__init__(pipeline, rid)
        object.__setattr__(self, "_cls", cls)
        object.__setattr__(self, "_device", device)

    def __getattr__(self, name):
        if name == "build":
            def build(*args, **kwargs):
                self._p._recordCall(self._rid, "build", args, kwargs)
                return self

            return build
        return super().__getattr__(name)


class QueueProxy:
    def __init__(self, opid):
        self._opid = opid
        self._real = None

    def _bind(self, real):
        self._real = real

    def __getattr__(self, name):
        real = self.__dict__.get("_real")
        if real is None:
            raise RuntimeError("dai2dai: queues are live on the master after start()")
        return getattr(real, name)


class Pipeline:
    def __init__(self, createImplicitDevice=False, devices=None, startTimeout=60.0):
        if createImplicitDevice and devices is None:
            raise ValueError("dai2dai POC: use Pipeline(False) with addDevice(), or Pipeline(devices=[...])")
        self._g = Graph()
        self._devices = {}
        self._order = []
        self._queues = {}
        self._session = None
        self._timeout = startTimeout
        self._self = None
        self._master = MASTER
        self._group = devices is not None
        if devices:
            for ident in devices:
                self._add(ident, "group")
            self._self = self._findSelf()
            self._master = self._order[0]

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.stop()
        return False

    def _add(self, ident, mode):
        host, port = _resolveAddress(ident)
        ref = DeviceRef(ident, host, port, mode)
        self._devices[ident] = ref
        self._order.append(ident)
        return ref

    def _findSelf(self):
        forced = os.environ.get("DAI2DAI_SELF")
        devices = [self._devices[n] for n in self._order]
        if forced:
            for d in devices:
                if forced in (d.name, d.host, "%s:%d" % (d.host, d.port)):
                    return d.name
            return None
        local = [d.name for d in devices if _isLocalAddress(d.host)]
        if len(local) > 1:
            raise RuntimeError("dai2dai: several listed devices are local (%s); set DAI2DAI_SELF" % ", ".join(local))
        return local[0] if local else None

    def addDevice(self, idOrAddress, wait=False):
        return self._add(idOrAddress, "wait" if wait else "launch")

    def getDevices(self):
        return [self._devices[n] for n in self._order]

    def isMaster(self):
        return not self._group or self._self == self._master

    def create(self, nodeClass, device=None):
        owner = device.name if device is not None else self._master
        index = len(self._g.nodeOwner)
        self._g.nodeOwner[index] = owner
        self._g.add({"k": "create", "node": index, "cls": classDesc(nodeClass), "owner": owner})
        return NodeProxy(self, ["n", index], nodeClass, device)

    def _refOf(self, value):
        return value._rid if isinstance(value, _Ref) else None

    def _recordCall(self, target, method, args, kwargs):
        opid = self._g.add({
            "k": "call", "target": target, "m": method,
            "args": encode(list(args), self._refOf), "kw": encode(dict(kwargs), self._refOf),
            "owner": self._g.owner(target),
        })
        return _Ref(self, ["o", opid])

    def _recordSet(self, target, name, value):
        self._g.add({"k": "set", "target": target, "name": name,
                     "value": encode(value, self._refOf), "owner": self._g.owner(target)})

    def _recordLink(self, out, inp):
        self._g.add({"k": "link", "out": out._rid, "in": inp._rid})

    def _recordOutQ(self, out, args, kwargs):
        opid = self._g.add({"k": "outq", "out": out._rid,
                            "args": encode(list(args), self._refOf), "kw": encode(dict(kwargs), self._refOf)})
        self._queues[opid] = QueueProxy(opid)
        return self._queues[opid]

    def _recordInQ(self, inp, args, kwargs):
        opid = self._g.add({"k": "inq", "in": inp._rid,
                            "args": encode(list(args), self._refOf), "kw": encode(dict(kwargs), self._refOf)})
        self._queues[opid] = QueueProxy(opid)
        return self._queues[opid]

    def start(self):
        if self._group and self._self is None:
            raise RuntimeError("dai2dai: this machine is not one of the group's devices (%s); a group runs on its "
                               "listed devices only" % ", ".join(self._order))
        if not self.isMaster():
            from .participant import runGroupMember

            os.environ.setdefault("DAI2DAI_ROLE", "device")
            runGroupMember(self, self._devices[self._self].port, self._timeout)
            return
        from .master import MasterSession

        self._session = MasterSession(self)
        self._session.start()

    def isRunning(self):
        return self._session is not None and self._session.running

    def stopReason(self):
        return None if self._session is None else self._session.stopReason

    def wait(self):
        while self.isRunning():
            time.sleep(0.1)

    def stop(self):
        if self._session is not None:
            self._session.stopAll("stopped by the master")
