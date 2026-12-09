"""depthai messages over a TCP socket.

ProtoSerializable messages (ImgFrame, ImgDetections, NNData, EncodedFrame, IMUData, PointCloudData, ...)
go through depthai's own protobuf serialization; a plain dai.Buffer goes as data plus sequence number
and timestamps. Anything else is refused with a clear error.
"""

import datetime
import os
import socket
import struct
import tempfile
import threading

import depthai as dai

_HEADER = struct.Struct("!4sHQ")
_MAGIC = b"D2D1"
_BUFFER_META = struct.Struct("!qdd")
_local = threading.local()
_PROTO = getattr(dai, "ProtoSerializable", None)


def _scratchPath():
    path = getattr(_local, "path", None)
    if path is None:
        base = "/dev/shm" if os.path.isdir("/dev/shm") else tempfile.gettempdir()
        path = os.path.join(base, "dai2dai-%d-%d.bin" % (os.getpid(), threading.get_ident()))
        _local.path = path
    return path


def encodeMessage(msg):
    name = type(msg).__name__
    if _PROTO is not None and isinstance(msg, _PROTO):
        path = _scratchPath()
        msg.save(path)
        with open(path, "rb") as f:
            return name, f.read()
    if type(msg) is dai.Buffer:
        meta = _BUFFER_META.pack(
            msg.getSequenceNum(), msg.getTimestamp().total_seconds(), msg.getTimestampDevice().total_seconds()
        )
        return "Buffer", meta + bytes(msg.getData())
    raise TypeError("dai2dai POC cannot send a %s between devices" % name)


def decodeMessage(name, payload):
    if name == "Buffer":
        seq, ts, tsDevice = _BUFFER_META.unpack_from(payload)
        msg = dai.Buffer()
        msg.setData(payload[_BUFFER_META.size :])
        msg.setSequenceNum(seq)
        msg.setTimestamp(datetime.timedelta(seconds=ts))
        msg.setTimestampDevice(datetime.timedelta(seconds=tsDevice))
        return msg
    msg = getattr(dai, name)()
    path = _scratchPath()
    with open(path, "wb") as f:
        f.write(payload)
    msg.load(path)
    return msg


def sendMessage(sock, msg):
    name, payload = encodeMessage(msg)
    nameBytes = name.encode()
    sock.sendall(_HEADER.pack(_MAGIC, len(nameBytes), len(payload)) + nameBytes)
    sock.sendall(payload)
    return _HEADER.size + len(nameBytes) + len(payload)


def _recvExact(sock, size):
    parts = []
    while size:
        chunk = sock.recv(min(size, 1 << 20))
        if not chunk:
            raise ConnectionError("peer closed the stream")
        parts.append(chunk)
        size -= len(chunk)
    return b"".join(parts)


def recvMessage(sock):
    magic, nameLen, payloadLen = _HEADER.unpack(_recvExact(sock, _HEADER.size))
    if magic != _MAGIC:
        raise ConnectionError("bad stream header")
    name = _recvExact(sock, nameLen).decode()
    payload = _recvExact(sock, payloadLen)
    return decodeMessage(name, payload), _HEADER.size + nameLen + payloadLen


def tuneSocket(sock):
    sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4 << 20)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 4 << 20)
