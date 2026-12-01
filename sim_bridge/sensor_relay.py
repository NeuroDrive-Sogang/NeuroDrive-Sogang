"""Forward Unity sensor telemetry to the simulated sensor nodes; collect drive commands.

Each ROS node owns a Unix stream socket; this relay connects to it and sends
length-prefixed JSON frames (4-byte big-endian length + UTF-8 JSON). Streams
are used because a 1280x720 JPEG exceeds the Unix datagram limit. The VESC
node answers on its connection with "command" frames carrying Unity
throttle/steering, which the receiver places in the next Bridge reply.
"""
import asyncio
import json
import logging
import math
from pathlib import Path
import re
import struct
import time

LOG = logging.getLogger("autodrive_receiver")
CACHE_DIR = Path.home() / ".cache/f1tenth-sim"
DEFAULT_LIDAR_SOCKET = str(CACHE_DIR / "lidar.sock")
DEFAULT_OAK_SOCKET = str(CACHE_DIR / "oak.sock")
DEFAULT_VESC_SOCKET = str(CACHE_DIR / "vesc.sock")
HEADER = struct.Struct("!I")
MAX_FRAME_BYTES = 8 * 1024 * 1024
VEHICLE_KEY = re.compile(r"^V([1-9][0-9]*) ")


class StreamChannel:
    """One reconnecting Unix stream connection to a sensor node."""

    def __init__(self, name, path, on_frame=None, high_water=4 * 1024 * 1024, retry_sec=1.0):
        self.name = name
        self.path = str(path)
        self.on_frame = on_frame
        self.high_water = high_water
        self.retry_sec = retry_sec
        self.writer = None
        self.reader_task = None
        self.frames_sent = 0
        self.frames_dropped = 0
        self.frames_received = 0
        self.last_error = None
        self._next_attempt = 0.0

    @property
    def connected(self):
        return self.writer is not None and not self.writer.transport.is_closing()

    async def send(self, obj):
        if not self.connected and not await self._connect():
            return False
        try:
            payload = json.dumps(obj, allow_nan=False, separators=(",", ":")).encode()
        except ValueError as error:
            self.frames_dropped += 1
            self._note(f"frame not serialisable: {error}")
            return False
        if len(payload) > MAX_FRAME_BYTES or self.writer.transport.get_write_buffer_size() > self.high_water:
            self.frames_dropped += 1  # node is slower than Unity; keep only fresh frames
            return False
        try:
            self.writer.write(HEADER.pack(len(payload)) + payload)
        except (OSError, RuntimeError) as error:
            self._disconnect(str(error) or "write failed")
            return False
        self.frames_sent += 1
        return True

    async def _connect(self):
        now = time.monotonic()
        if now < self._next_attempt:
            return False
        self._next_attempt = now + self.retry_sec
        try:
            reader, writer = await asyncio.open_unix_connection(self.path)
        except OSError as error:
            self._note(f"{self.name} node unavailable ({error.strerror or error}); sensor reception continues")
            return False
        self.writer = writer
        self.last_error = None
        LOG.info("%s node connected via %s", self.name, self.path)
        self.reader_task = asyncio.ensure_future(self._read_loop(reader))
        return True

    async def _read_loop(self, reader):
        try:
            while True:
                size = HEADER.unpack(await reader.readexactly(HEADER.size))[0]
                if size > MAX_FRAME_BYTES:
                    raise ValueError("oversized frame from node")
                payload = await reader.readexactly(size)
                try:
                    frame = json.loads(payload)
                except ValueError:
                    continue
                self.frames_received += 1
                if self.on_frame is not None:
                    self.on_frame(frame)
        except asyncio.CancelledError:
            raise
        except (asyncio.IncompleteReadError, ConnectionError, OSError, ValueError) as error:
            self._disconnect(str(error) or "connection closed")

    def _note(self, message):
        if message != self.last_error:
            LOG.info("%s", message)
            self.last_error = message

    def _disconnect(self, reason):
        writer, self.writer = self.writer, None
        if writer is not None:
            try:
                writer.close()
            except Exception:  # noqa: BLE001 - best effort during teardown
                pass
        task, self.reader_task = self.reader_task, None
        if task is not None and task is not asyncio.current_task() and not task.done():
            task.cancel()
        self._note(f"{self.name} node disconnected ({reason})")

    def status(self):
        return {"socket_path": self.path, "connected": self.connected,
                "frames_sent": self.frames_sent, "frames_dropped": self.frames_dropped,
                "frames_received": self.frames_received, "last_error": self.last_error}

    async def close(self):
        task = self.reader_task
        self._disconnect("closed")
        if task is not None:
            try:
                await task
            except (asyncio.CancelledError, Exception):  # noqa: BLE001
                pass


def _finite_unit(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("command must be finite")
    return max(-1.0, min(1.0, number))


class SensorRelay:
    def __init__(self, lidar_path=None, oak_path=None, vesc_path=None, command_timeout=0.5):
        self.channels = {}
        if lidar_path:
            self.channels["lidar"] = StreamChannel("LiDAR", lidar_path)
        if oak_path:
            self.channels["oak"] = StreamChannel("OAK", oak_path)
        if vesc_path:
            self.channels["vesc"] = StreamChannel("VESC", vesc_path, on_frame=self._on_vesc_frame)
        self.command_timeout = command_timeout
        self.commands = {}
        self.rejected_commands = 0

    async def forward(self, data):
        now = time.monotonic()
        vehicles = sorted({int(m.group(1)) for key in data if (m := VEHICLE_KEY.match(key))})
        for vehicle in vehicles:
            prefix = f"V{vehicle} "

            def field(name, prefix=prefix):
                return data.get(prefix + name)

            lidar = self.channels.get("lidar")
            if lidar is not None and field("LIDAR Range Array") is not None:
                await lidar.send({
                    "type": "lidar", "vehicle_id": vehicle,
                    "ranges": field("LIDAR Range Array"),
                    "intensities": field("LIDAR Intensity Array"),
                    "scan_rate_hz": field("LIDAR Scan Rate"),
                    "angular_range": field("LIDAR Angular Range"),
                    "linear_range": field("LIDAR Linear Range"),
                    "received_monotonic": now})
            oak = self.channels.get("oak")
            if oak is not None and (field("Angular Velocity") is not None
                                    or field("Front Camera Image") is not None):
                await oak.send({
                    "type": "oak", "vehicle_id": vehicle,
                    "angular_velocity": field("Angular Velocity"),
                    "linear_acceleration": field("Linear Acceleration"),
                    "orientation_quaternion": field("Orientation Quaternion"),
                    "linear_velocity": field("Linear Velocity"),
                    "image": field("Front Camera Image"),
                    "received_monotonic": now})
            vesc = self.channels.get("vesc")
            if vesc is not None and field("Linear Velocity") is not None:
                await vesc.send({
                    "type": "vesc", "vehicle_id": vehicle,
                    "linear_velocity": field("Linear Velocity"),
                    "encoder_ticks": field("Encoder Ticks"),
                    "throttle": field("Throttle"),
                    "steering": field("Steering"),
                    "received_monotonic": now})

    def _on_vesc_frame(self, frame):
        try:
            if not isinstance(frame, dict) or frame.get("type") != "command":
                raise ValueError("not a command frame")
            vehicle = int(frame["vehicle_id"])
            if vehicle < 1:
                raise ValueError("invalid vehicle id")
            self.commands[vehicle] = {"throttle": _finite_unit(frame["throttle"]),
                                      "steering": _finite_unit(frame["steering"]),
                                      "received_monotonic": time.monotonic()}
        except (ValueError, KeyError, TypeError):
            self.rejected_commands += 1

    def command(self, vehicle, now=None):
        """Latest fresh command for a vehicle, or None (Unity then receives 0/0)."""
        entry = self.commands.get(vehicle)
        if entry is None:
            return None
        now = time.monotonic() if now is None else now
        if now - entry["received_monotonic"] > self.command_timeout:
            return None
        return entry

    def status(self):
        now = time.monotonic()
        return {"enabled": True,
                "channels": {name: channel.status() for name, channel in self.channels.items()},
                "commands": {str(v): {"throttle": c["throttle"], "steering": c["steering"],
                                      "age_sec": round(now - c["received_monotonic"], 3),
                                      "fresh": self.command(v, now) is not None}
                             for v, c in self.commands.items()},
                "rejected_commands": self.rejected_commands,
                "command_timeout_sec": self.command_timeout}

    async def close(self):
        for channel in self.channels.values():
            await channel.close()
