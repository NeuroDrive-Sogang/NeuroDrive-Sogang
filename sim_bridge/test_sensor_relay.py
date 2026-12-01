"""Relay framing, reconnection and command round trip against a fake sensor node."""
import asyncio
import json
import struct
import tempfile
import time
import unittest
from pathlib import Path

from receiver import build_reply
from sensor_relay import HEADER, SensorRelay, StreamChannel


class FakeNode:
    """Minimal stand-in for a ROS node: records frames, can answer with commands."""

    def __init__(self, path):
        self.path = str(path)
        self.frames = []
        self.writers = []
        self.server = None

    async def start(self):
        self.server = await asyncio.start_unix_server(self._serve, path=self.path)

    async def _serve(self, reader, writer):
        self.writers.append(writer)
        try:
            while True:
                size = struct.unpack("!I", await reader.readexactly(4))[0]
                self.frames.append(json.loads(await reader.readexactly(size)))
        except (asyncio.IncompleteReadError, ConnectionError):
            pass
        finally:
            writer.close()

    def send(self, obj):
        payload = json.dumps(obj).encode()
        for writer in self.writers:
            writer.write(HEADER.pack(len(payload)) + payload)

    async def stop(self):
        self.server.close()
        await self.server.wait_closed()
        for writer in self.writers:
            writer.close()


async def wait_for(predicate, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        await asyncio.sleep(0.01)
    return False


class SensorRelayTest(unittest.IsolatedAsyncioTestCase):
    async def test_frames_commands_timeout_and_reconnect(self):
        with tempfile.TemporaryDirectory(prefix="f1tenth-relay-") as folder:
            vesc_path = Path(folder) / "vesc.sock"
            lidar_path = Path(folder) / "lidar.sock"
            relay = SensorRelay(lidar_path=lidar_path, vesc_path=vesc_path, command_timeout=0.2)
            data = {"V1 Linear Velocity": "1.2000 0.0000 0.0000", "V1 Encoder Ticks": "10 11",
                    "V1 Throttle": "0.1000", "V1 Steering": "0.0000",
                    "V1 LIDAR Range Array": "H4sIAAAAAAAAA8tLLQEAJ6g3GwMAAAA=",
                    "V1 LIDAR Scan Rate": "30.0000", "V1 LIDAR Angular Range": "-90 90 0.25",
                    "V2 Linear Velocity": "0 0 0"}
            # No node yet: forwarding must not block and must report the absence once.
            await relay.forward(data)
            self.assertFalse(relay.channels["vesc"].connected)
            self.assertIn("unavailable", relay.channels["vesc"].last_error)
            self.assertEqual(build_reply(data, relay.command)["V1 Throttle"], "0")

            node = FakeNode(vesc_path)
            await node.start()
            relay.channels["vesc"]._next_attempt = 0.0
            await relay.forward(data)
            self.assertTrue(await wait_for(lambda: len(node.frames) >= 2))
            self.assertEqual([f["vehicle_id"] for f in node.frames], [1, 2])
            self.assertEqual(node.frames[0]["type"], "vesc")
            self.assertEqual(node.frames[0]["linear_velocity"], "1.2000 0.0000 0.0000")
            self.assertEqual(node.frames[0]["encoder_ticks"], "10 11")
            self.assertNotIn("ranges", node.frames[0])

            node.send({"type": "command", "vehicle_id": 1, "throttle": 0.25, "steering": -0.5,
                       "sent_monotonic": time.monotonic()})
            node.send({"type": "command", "vehicle_id": 1, "throttle": "nan", "steering": 0})
            node.send({"type": "command", "vehicle_id": 3, "throttle": 7, "steering": -9})
            self.assertTrue(await wait_for(lambda: relay.channels["vesc"].frames_received == 3))
            reply = build_reply(data, relay.command)
            self.assertEqual(reply["V1 Throttle"], "0.2500")
            self.assertEqual(reply["V1 Steering"], "-0.5000")
            self.assertEqual(reply["V2 Throttle"], "0")
            self.assertEqual(relay.rejected_commands, 1)
            self.assertEqual(relay.command(3), {"throttle": 1.0, "steering": -1.0,
                                                "received_monotonic": relay.commands[3]["received_monotonic"]})
            await asyncio.sleep(0.25)
            self.assertIsNone(relay.command(1))
            self.assertEqual(build_reply(data, relay.command)["V1 Throttle"], "0")
            status = relay.status()
            self.assertTrue(status["channels"]["vesc"]["connected"])
            self.assertFalse(status["commands"]["1"]["fresh"])

            # Node restart: the relay notices the closed connection and reconnects.
            await node.stop()
            self.assertTrue(await wait_for(lambda: not relay.channels["vesc"].connected))
            node = FakeNode(vesc_path)
            await node.start()
            relay.channels["vesc"]._next_attempt = 0.0
            await relay.forward(data)
            self.assertTrue(await wait_for(lambda: len(node.frames) >= 1))
            await node.stop()
            await relay.close()

    async def test_slow_node_drops_frames_instead_of_blocking(self):
        with tempfile.TemporaryDirectory(prefix="f1tenth-relay-") as folder:
            path = Path(folder) / "oak.sock"
            stop = asyncio.Event()

            async def never_reads(reader, writer):
                await stop.wait()
                writer.close()

            server = await asyncio.start_unix_server(never_reads, path=str(path))
            channel = StreamChannel("OAK", path, high_water=64 * 1024)
            big = {"type": "oak", "image": "x" * (512 * 1024)}
            sent = int(await channel.send(big))
            await asyncio.sleep(0.05)  # let the server accept before flooding it
            for _ in range(39):
                sent += await channel.send(big)
            self.assertGreater(channel.frames_dropped, 0)
            self.assertLess(sent, 40)
            await channel.close()
            stop.set()
            server.close()
            await server.wait_closed()


if __name__ == "__main__":
    unittest.main()
