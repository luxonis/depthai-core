"""Data connections between participants: one TCP connection per stream.

Who connects: the master starts every connection it is part of (so the master never has to accept
connections); between two devices the consumer connects to the producer. The other side's data
server hands the accepted socket to the bridge that waits for that stream key.
"""

import socket
import threading
import time

from .wire import tuneSocket

STREAM_TIMEOUT_S = 30.0


class DataServer:
    def __init__(self, port):
        self.port = port
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind(("0.0.0.0", port))
        self._sock.listen(64)
        self._ready = {}
        self._cond = threading.Condition()
        self._closed = False
        threading.Thread(target=self._acceptLoop, name="dai2dai-data-accept", daemon=True).start()

    def _acceptLoop(self):
        while not self._closed:
            try:
                conn, _ = self._sock.accept()
            except OSError:
                return
            threading.Thread(target=self._handshake, args=(conn,), daemon=True).start()

    def _handshake(self, conn):
        try:
            conn.settimeout(10.0)
            key = b""
            while not key.endswith(b"\n"):
                chunk = conn.recv(1)
                if not chunk:
                    conn.close()
                    return
                key += chunk
            conn.settimeout(None)
            tuneSocket(conn)
        except OSError:
            conn.close()
            return
        with self._cond:
            old = self._ready.pop(key[:-1].decode(), None)
            if old is not None:
                old.close()
            self._ready[key[:-1].decode()] = conn
            self._cond.notify_all()

    def wait(self, key, isAlive, timeout=STREAM_TIMEOUT_S):
        deadline = time.monotonic() + timeout
        with self._cond:
            while key not in self._ready:
                if not isAlive() or time.monotonic() > deadline:
                    raise TimeoutError("dai2dai: stream %s never connected" % key)
                self._cond.wait(0.2)
            return self._ready.pop(key)

    def reset(self):
        with self._cond:
            for conn in self._ready.values():
                conn.close()
            self._ready.clear()

    def close(self):
        self._closed = True
        self.reset()
        try:
            self._sock.close()
        except OSError:
            pass


class Connector:
    def __init__(self, me, master, peers, server):
        self.me = me
        self.master = master
        self.peers = peers
        self.server = server

    def open(self, key, producer, consumer, isAlive):
        if self.master in (producer, consumer):
            initiator = self.master
        else:
            initiator = consumer
        if self.me != initiator:
            return self.server.wait(key, isAlive)
        other = consumer if self.me == producer else producer
        host, port = self.peers[other]
        deadline = time.monotonic() + STREAM_TIMEOUT_S
        lastError = None
        while time.monotonic() < deadline and isAlive():
            try:
                sock = socket.create_connection((host, port + 1), timeout=3.0)
                sock.settimeout(None)
                tuneSocket(sock)
                sock.sendall(key.encode() + b"\n")
                return sock
            except OSError as e:
                lastError = e
                time.sleep(0.2)
        raise TimeoutError("dai2dai: could not open stream %s to %s (%s)" % (key, other, lastError))
