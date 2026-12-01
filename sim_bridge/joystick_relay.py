"""Forward only keyboard telemetry to the local ROS adapter (no TCP port)."""
import json
import logging
from pathlib import Path
import re
import socket
import time

LOG = logging.getLogger("autodrive_receiver")
DEFAULT_JOY_SOCKET = str(Path.home() / ".cache/f1tenth-sim/joystick.sock")


class JoystickRelay:
    def __init__(self, path):
        self.path = str(path)
        self.socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.forwarded_packets = 0
        self.last_error = None

    def forward(self, data):
        vehicles = sorted({int(m.group(1)) for key in data
                           if (m := re.fullmatch(r"V([1-9][0-9]*) Joystick Axes", key))})
        for vehicle in vehicles:
            prefix = f"V{vehicle} Joystick "
            packet = {"vehicle_id": vehicle, "axes": data[prefix + "Axes"],
                      "buttons": data.get(prefix + "Buttons"),
                      "active": data.get(prefix + "Active", "0"),
                      "received_monotonic": time.monotonic()}
            try:
                raw = json.dumps(packet, allow_nan=False, separators=(",", ":")).encode()
                if len(raw) > 8192:
                    raise ValueError("joystick telemetry exceeds 8192 bytes")
                self.socket.sendto(raw, self.path)
                if self.last_error:
                    LOG.info("Joystick ROS adapter connected via %s", self.path)
                self.forwarded_packets += 1
                self.last_error = None
            except (OSError, ValueError) as error:
                message = str(error)
                if message != self.last_error:
                    LOG.info("Joystick adapter unavailable (%s); sensor reception continues", message)
                self.last_error = message

    def status(self):
        return {"enabled": True, "socket_path": self.path,
                "forwarded_packets": self.forwarded_packets, "last_error": self.last_error}

    def close(self):
        self.socket.close()
