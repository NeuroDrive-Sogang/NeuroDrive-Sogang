"""Local IPC between the Socket.IO receiver and the simulated sensor nodes.

Each node owns one Unix *stream* socket (the joystick node keeps its datagram
socket). The receiver connects and sends length-prefixed JSON frames:
4-byte big-endian payload length followed by UTF-8 JSON. Stream sockets are
used because camera JPEG frames exceed the Unix datagram limit
(net.core.wmem_max, 212992 bytes by default). A node may send frames back on
the same connection; the VESC node returns drive commands this way.
"""
import errno
import json
import os
from pathlib import Path
import socket
import stat
import struct

HEADER = struct.Struct('!I')
MAX_FRAME_BYTES = 8 * 1024 * 1024
MAX_CLIENTS = 4
MAX_PENDING_OUT = 256 * 1024


def encode_frame(obj):
    payload = json.dumps(obj, allow_nan=False, separators=(',', ':')).encode()
    if len(payload) > MAX_FRAME_BYTES:
        raise ValueError('frame exceeds %d bytes' % MAX_FRAME_BYTES)
    return HEADER.pack(len(payload)) + payload


class _Client:
    def __init__(self, sock):
        self.sock = sock
        self.inbox = bytearray()
        self.outbox = bytearray()


class FrameServer:
    """Non-blocking Unix stream server polled from a ROS timer."""

    def __init__(self, path, max_frame_bytes=MAX_FRAME_BYTES):
        self.path = Path(path).expanduser()
        if not self.path.is_absolute() or len(os.fsencode(self.path)) > 107:
            raise ValueError('invalid Unix socket path: %s' % self.path)
        self.max_frame_bytes = int(max_frame_bytes)
        self._listener = None
        self._inode = None
        self._clients = []
        self.frames_received = 0
        self.frames_sent = 0
        self.decode_errors = 0
        self.dropped_clients = 0
        self._bind()

    @property
    def client_count(self):
        return len(self._clients)

    def _bind(self):
        self.path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        if self.path.exists() or self.path.is_symlink():
            existing = self.path.lstat()
            if not stat.S_ISSOCK(existing.st_mode) or existing.st_uid != os.getuid():
                raise RuntimeError('refusing to replace a non-owned socket: %s' % self.path)
            with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as probe:
                try:
                    probe.connect(str(self.path))
                except OSError as error:
                    if error.errno not in (errno.ECONNREFUSED, errno.ENOENT):
                        raise
                else:
                    raise RuntimeError('another node is already serving %s' % self.path)
            self.path.unlink(missing_ok=True)
        listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        try:
            listener.bind(str(self.path))
            os.chmod(self.path, 0o600)
            self._inode = self.path.stat().st_ino
            listener.listen(MAX_CLIENTS)
            listener.setblocking(False)
        except Exception:
            listener.close()
            raise
        self._listener = listener

    def _drop(self, client):
        try:
            client.sock.close()
        finally:
            if client in self._clients:
                self._clients.remove(client)

    def _accept(self):
        while True:
            try:
                sock, _ = self._listener.accept()
            except (BlockingIOError, InterruptedError):
                return
            except OSError:
                return
            if len(self._clients) >= MAX_CLIENTS:
                sock.close()
                self.dropped_clients += 1
                continue
            sock.setblocking(False)
            self._clients.append(_Client(sock))

    def poll(self, max_bytes_per_client=1 << 20):
        """Accept clients, read what is available and return decoded frames (oldest first)."""
        self._accept()
        frames = []
        for client in list(self._clients):
            received = 0
            while received < max_bytes_per_client:
                try:
                    chunk = client.sock.recv(256 * 1024)
                except (BlockingIOError, InterruptedError):
                    break
                except OSError:
                    chunk = b''
                if not chunk:
                    self._drop(client)
                    break
                client.inbox += chunk
                received += len(chunk)
            self._flush(client)
            frames.extend(self._parse(client))
        return frames

    def _parse(self, client):
        frames = []
        buffer = client.inbox
        while len(buffer) >= HEADER.size:
            size = HEADER.unpack_from(buffer)[0]
            if size > self.max_frame_bytes:
                self.decode_errors += 1
                self._drop(client)
                break
            if len(buffer) < HEADER.size + size:
                break
            payload = bytes(buffer[HEADER.size:HEADER.size + size])
            del buffer[:HEADER.size + size]
            try:
                frames.append(json.loads(payload))
                self.frames_received += 1
            except ValueError:
                self.decode_errors += 1
        return frames

    def send(self, obj):
        """Queue a frame for every connected client; slow readers are disconnected."""
        data = encode_frame(obj)
        delivered = 0
        for client in list(self._clients):
            client.outbox += data
            if self._flush(client):
                delivered += 1
        self.frames_sent += 1 if delivered else 0
        return delivered

    def _flush(self, client):
        while client.outbox:
            try:
                sent = client.sock.send(client.outbox)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                self._drop(client)
                return False
            del client.outbox[:sent]
        if len(client.outbox) > MAX_PENDING_OUT:
            self._drop(client)
            self.dropped_clients += 1
            return False
        return client in self._clients

    def close(self):
        for client in list(self._clients):
            self._drop(client)
        if self._listener is not None:
            self._listener.close()
            self._listener = None
        try:
            if self.path.exists() and self.path.lstat().st_ino == self._inode:
                self.path.unlink()
        except OSError:
            pass
