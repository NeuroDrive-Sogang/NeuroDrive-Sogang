"""Local socket link to the Unity bridge (sim_bridge/receiver.py). No ROS imports.

This node listens on a Unix stream socket; receiver.py connects to it. Both directions carry frames of
4-byte big-endian length + UTF-8 JSON (the format receiver.py already uses for the sim nodes).
Non-blocking: poll() is called from a ROS timer and never waits.
"""
import errno
import json
import os
import socket
import stat
import struct

HEADER = struct.Struct('!I')
MAX_FRAME_BYTES = 1024 * 1024


class FrameLink:
    def __init__(self, path):
        self.path = os.path.expanduser(path)
        if len(os.fsencode(self.path)) > 107:
            raise ValueError(f'socket path too long: {self.path}')
        os.makedirs(os.path.dirname(self.path), mode=0o700, exist_ok=True)
        if os.path.lexists(self.path):
            if not stat.S_ISSOCK(os.lstat(self.path).st_mode):
                raise RuntimeError(f'{self.path} exists and is not a socket')
            probe = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
            try:
                probe.connect(self.path)
            except OSError as error:
                if error.errno not in (errno.ECONNREFUSED, errno.ENOENT):
                    raise
            else:
                raise RuntimeError(f'another node already serves {self.path} (is sim_vesc running?)')
            finally:
                probe.close()
            os.unlink(self.path)
        self._listener = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self._listener.bind(self.path)
        os.chmod(self.path, 0o600)
        self._listener.listen(1)
        self._listener.setblocking(False)
        self._client = None
        self._inbox = bytearray()

    @property
    def connected(self):
        return self._client is not None

    def _drop(self):
        if self._client is not None:
            self._client.close()
        self._client = None
        self._inbox = bytearray()

    def poll(self):
        """Returns the frames (dicts) that arrived since the last call, oldest first."""
        try:
            client, _ = self._listener.accept()
            client.setblocking(False)
            self._drop()                       # a new connection replaces the old one
            self._client = client
        except (BlockingIOError, InterruptedError):
            pass
        if self._client is None:
            return []
        while True:
            try:
                chunk = self._client.recv(65536)
            except (BlockingIOError, InterruptedError):
                break
            except OSError:
                chunk = b''
            if not chunk:
                self._drop()
                return []
            self._inbox += chunk
        frames = []
        while len(self._inbox) >= HEADER.size:
            size = HEADER.unpack_from(self._inbox)[0]
            if size > MAX_FRAME_BYTES:
                self._drop()
                break
            if len(self._inbox) < HEADER.size + size:
                break
            payload = bytes(self._inbox[HEADER.size:HEADER.size + size])
            del self._inbox[:HEADER.size + size]
            try:
                frames.append(json.loads(payload))
            except ValueError:
                pass
        return frames

    def send(self, frame):
        """Send one frame; returns False when nobody is connected or the peer does not read."""
        if self._client is None:
            return False
        payload = json.dumps(frame, allow_nan=False, separators=(',', ':')).encode()
        try:
            self._client.sendall(HEADER.pack(len(payload)) + payload)
            return True
        except (BlockingIOError, InterruptedError, OSError):
            self._drop()
            return False

    def close(self):
        self._drop()
        self._listener.close()
        try:
            os.unlink(self.path)
        except OSError:
            pass
