"""Exercise the actual Unity wire format, rather than a modern Socket.IO client."""
import asyncio
import base64
import gzip
import json
import unittest

from aiohttp import ClientSession, web

from receiver import create_app


class UnityProtocolTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.runner = web.AppRunner(create_app(log_interval=0.001))
        await self.runner.setup()
        site = web.TCPSite(self.runner, "127.0.0.1", 0)
        await site.start()
        self.port = site._server.sockets[0].getsockname()[1]
        self.client = ClientSession()

    async def asyncTearDown(self):
        await self.client.close()
        await self.runner.cleanup()

    async def test_unity_eio4_url_legacy_events_ping_and_sensor_payload(self):
        url = f"http://127.0.0.1:{self.port}/socket.io/?EIO=4&transport=websocket"
        async with self.client.ws_connect(url) as ws:
            messages = [await ws.receive_str(timeout=3), await ws.receive_str(timeout=3)]
            self.assertTrue(any(msg.startswith("0{") for msg in messages))
            self.assertIn("40", messages)
            # Unity does not send a namespace CONNECT packet. Send telemetry now.
            payload = {
                "V1 Throttle": "0.2", "V1 Steering": "-0.3",
                "V1 Angular Velocity": "0 0 0.1",
                "V1 Linear Acceleration": "0.2 0 9.81",
                "V1 Encoder Ticks": "12 12",
                "V1 Joystick Axes": "0 1.0000 -1.0000",
                "V1 Joystick Buttons": "0 0 0 0 0 0 0 0 1 1",
                "V1 Joystick Active": "1",
                "V1 Joystick Source": "keyboard",
                "V1 LIDAR Range Array": base64.b64encode(
                    gzip.compress(b"1.5\n2.0\n0\nInfinity")).decode(),
                "V1 Front Camera Image": base64.b64encode(b"\xff\xd8test\xff\xd9").decode(),
                "V1 Tire Frictions": "0.7 0.8 0.9 1.0",
                "TL1 State": "2",
            }
            await ws.send_str("42" + json.dumps(["Bridge", payload]))
            reply = json.loads((await ws.receive_str(timeout=3))[2:])
            self.assertEqual(reply[0], "Bridge")
            command = reply[1]
            self.assertEqual(command["V1 Throttle"], "0")
            self.assertEqual(command["V1 Steering"], "0")
            self.assertEqual(command["V1 Reset"], "False")
            self.assertEqual(command["V1 u_FL"], "0.7")
            self.assertEqual(command["TL1 State"], "2")
            self.assertNotIn("V1 Front Camera Image", command)
            await ws.send_str("2")
            self.assertEqual(await ws.receive_str(timeout=3), "3")
            async with self.client.get(f"http://127.0.0.1:{self.port}/health") as response:
                health = await response.json()
            self.assertEqual(health["connected_clients"], 1)
            self.assertEqual(health["received_frames"], 1)
            self.assertEqual(health["latest_summary"]["1"]["LIDAR Range Array"],
                             {"samples": 4, "valid_samples": 2,
                              "invalid_samples": 2, "minimum_m": 1.5})
            self.assertEqual(health["latest_summary"]["1"]["Front Camera Image"]["format"], "JPEG")
            self.assertEqual(health["latest_summary"]["1"]["Joystick Axes"], "0 1.0000 -1.0000")
            self.assertEqual(health["latest_summary"]["1"]["Joystick Buttons"], "0 0 0 0 0 0 0 0 1 1")
            self.assertEqual(health["latest_summary"]["1"]["Joystick Active"], "1")
            # Simulate multiple round trips: replying is necessary for telemetry to continue.
            for _ in range(2):
                await ws.send_str("42" + json.dumps(["Bridge", payload]))
                self.assertTrue((await ws.receive_str(timeout=3)).startswith('42["Bridge"'))

    async def test_malformed_sensor_is_reported_without_losing_the_connection(self):
        async with self.client.ws_connect(
                f"http://127.0.0.1:{self.port}/socket.io/?EIO=4&transport=websocket") as ws:
            await ws.receive_str(timeout=3)
            await ws.receive_str(timeout=3)
            await ws.send_str('42["Bridge",{"V1 LIDAR Range Array":"broken"}]')
            self.assertTrue((await ws.receive_str(timeout=3)).startswith('42["Bridge"'))
            async with self.client.get(f"http://127.0.0.1:{self.port}/health") as response:
                health = await response.json()
            self.assertIn("decode_error", health["latest_summary"]["1"]["LIDAR Range Array"])
            await ws.send_str("2")
            self.assertEqual(await ws.receive_str(timeout=3), "3")


if __name__ == "__main__":
    unittest.main()
