"""Control channel (JSON lines over TCP) and constants shared by master and devices."""

import json
import socket
import threading
import time

PROTOCOL_VERSION = 1
DEFAULT_PORT = 11600
PING_INTERVAL_S = 1.0
PING_TIMEOUT_S = 5.0


class ChannelClosed(Exception):
    pass


class Channel:
    def __init__(self, sock, peer=""):
        self.sock = sock
        self.peer = peer
        self._buf = b""
        self._sendLock = threading.Lock()
        self._closed = False
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)

    def send(self, obj):
        data = (json.dumps(obj, separators=(",", ":")) + "\n").encode()
        with self._sendLock:
            if self._closed:
                raise ChannelClosed(self.peer)
            try:
                self.sock.sendall(data)
            except OSError as e:
                raise ChannelClosed("%s: %s" % (self.peer, e)) from e

    def recv(self, timeout=None):
        deadline = None if timeout is None else time.monotonic() + timeout
        while b"\n" not in self._buf:
            if deadline is not None:
                left = deadline - time.monotonic()
                if left <= 0:
                    raise TimeoutError("no message from %s" % self.peer)
                self.sock.settimeout(left)
            else:
                self.sock.settimeout(None)
            try:
                chunk = self.sock.recv(65536)
            except socket.timeout as e:
                raise TimeoutError("no message from %s" % self.peer) from e
            except OSError as e:
                raise ChannelClosed("%s: %s" % (self.peer, e)) from e
            if not chunk:
                raise ChannelClosed("%s closed the connection" % self.peer)
            self._buf += chunk
        line, self._buf = self._buf.split(b"\n", 1)
        return json.loads(line)

    def expect(self, kind, timeout=None):
        msg = self.recv(timeout)
        if msg.get("t") == "error":
            raise RuntimeError("%s: %s" % (self.peer, msg.get("msg")))
        if msg.get("t") != kind:
            raise RuntimeError("%s: expected %s, got %s" % (self.peer, kind, msg.get("t")))
        return msg

    def close(self):
        with self._sendLock:
            self._closed = True
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        self.sock.close()


def connectRetry(host, port, deadline, isCancelled=lambda: False):
    lastError = None
    while time.monotonic() < deadline and not isCancelled():
        try:
            return socket.create_connection((host, port), timeout=3.0)
        except OSError as e:
            lastError = e
            time.sleep(0.25)
    raise TimeoutError("could not reach %s:%d (%s)" % (host, port, lastError))
