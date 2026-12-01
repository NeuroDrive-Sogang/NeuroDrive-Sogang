#!/usr/bin/env python3
"""AutoDRIVE Socket.IO receiver. No ROS or physical-device access required."""
import argparse
import base64
import gzip
import hashlib
import io
import json
import logging
import math
import os
import re
import time
import zlib

from aiohttp import web
import socketio
from joystick_relay import DEFAULT_JOY_SOCKET, JoystickRelay
from sensor_relay import (DEFAULT_LIDAR_SOCKET, DEFAULT_OAK_SOCKET, DEFAULT_VESC_SOCKET,
                          SensorRelay)

LOG = logging.getLogger("autodrive_receiver")
VEHICLE_KEY = re.compile(r"^V([1-9][0-9]*) ")
MAX_SCAN_BYTES = 4 * 1024 * 1024


def decode_scan(encoded):
    """Unity DataCompressor: string[] -> newline UTF-8 -> gzip -> base64."""
    if not isinstance(encoded, str) or not encoded:
        return []
    compressed = base64.b64decode(encoded, validate=True)
    with gzip.GzipFile(fileobj=io.BytesIO(compressed)) as stream:
        raw = stream.read(MAX_SCAN_BYTES + 1)
    if len(raw) > MAX_SCAN_BYTES:
        raise ValueError("decoded LiDAR array exceeds 4 MiB")
    return [float(value) for value in raw.decode("utf-8").split()]


def numeric_vector(value):
    if isinstance(value, str):
        return [float(part) for part in value.split()]
    if isinstance(value, list):
        return [float(part) for part in value]
    return None


def summarize(data):
    """Keep diagnostic output small; never print images or full scans."""
    vehicles = {}
    for number in sorted({int(m.group(1)) for key in data if (m := VEHICLE_KEY.match(key))}):
        prefix = f"V{number} "
        state = {}
        for field in ("Speed", "Throttle", "Steering", "Encoder Ticks",
                      "Encoder Angles", "Position", "Angular Velocity",
                      "Linear Acceleration", "Linear Velocity", "LIDAR Scan Rate",
                      "LIDAR Angular Range", "LIDAR Linear Range"):
            if prefix + field in data:
                state[field] = data[prefix + field]
        for field in ("LIDAR Range Array", "LIDAR Intensity Array"):
            if prefix + field in data:
                try:
                    values = decode_scan(data[prefix + field])
                    finite = [v for v in values if math.isfinite(v) and v > 0]
                    state[field] = {"samples": len(values)}
                    if field == "LIDAR Range Array":
                        state[field].update({"valid_samples": len(finite),
                                             "invalid_samples": len(values) - len(finite),
                                             "minimum_m": min(finite) if finite else None})
                except (ValueError, OSError, EOFError, UnicodeError, zlib.error) as error:
                    state[field] = {"decode_error": str(error)}
        for field in ("Front Camera Image", "Rear Camera Image",
                      "Left Camera Image", "Right Camera Image"):
            if prefix + field in data:
                try:
                    image = base64.b64decode(data[prefix + field], validate=True)
                    state[field] = {"bytes": len(image),
                                    "format": "JPEG" if image.startswith(b"\xff\xd8") else "unknown",
                                    "sha256_12": hashlib.sha256(image).hexdigest()[:12]}
                except (TypeError, ValueError) as error:
                    state[field] = {"decode_error": str(error)}
        for field in ("Joystick Axes", "Joystick Buttons", "Joystick Active",
                      "Joystick Source", "ERPM", "Voltage"):
            if prefix + field in data:
                state[field] = data[prefix + field]
        vehicles[str(number)] = state
    return vehicles


def build_reply(data, command_lookup=None):
    """Reply to each Bridge event so Unity continues its telemetry loop.

    Values are strings because Socket.cs reads JSONObject.str. Throttle and
    steering come from the simulated VESC node when it has delivered a fresh
    command; otherwise they are 0 so an Autonomous-mode vehicle stays still.
    """
    reply = {key: value for key, value in data.items()
             if re.fullmatch(r"TL[1-9][0-9]* State", key)}
    reply.update({"Auto Time": "false", "Time Scale": "1", "Time": "12",
                  "Weather": "1", "Clouds": "0", "Fog": "0",
                  "Rain": "0", "Snow": "0"})
    for number in {int(m.group(1)) for key in data if (m := VEHICLE_KEY.match(key))}:
        prefix = f"V{number} "
        command = command_lookup(number) if command_lookup else None
        fields = {"Reset": "False", "CoSim": "0",
                  "Throttle": f"{command['throttle']:.4f}" if command else "0",
                  "Steering": f"{command['steering']:.4f}" if command else "0",
                  "Brake": "0", "Handbrake": "0",
                  "Linear Velocity": "0", "Angular Velocity": "0",
                  "Headlights": "0", "Indicators": "0"}
        # Optional tire-control scenes need all four coefficients. Preserve
        # reported coefficients when available; use 1 only for missing values.
        try:
            friction = numeric_vector(data.get(prefix + "Tire Frictions")) or []
        except (ValueError, TypeError):
            friction = []
        for i, wheel in enumerate(("FL", "FR", "RL", "RR")):
            fields["u_" + wheel] = str(friction[i]) if i < len(friction) else "1"
        reply.update({prefix + key: value for key, value in fields.items()})
    return reply


def neutral_reply(data):
    return build_reply(data, None)


def create_app(log_interval=1.0, joy_socket=None, lidar_socket=None, oak_socket=None,
               vesc_socket=None, command_timeout=0.5):
    sio = socketio.AsyncServer(
        async_mode="aiohttp", async_handlers=False,
        cors_allowed_origins=[], max_http_buffer_size=4 * 1024 * 1024,
        ping_interval=25, ping_timeout=60,
    )
    state = {"clients": set(), "received_frames": 0, "last_received_unix": None,
             "latest_keys": [], "latest_summary": {}, "last_summary_time": 0.0,
             "last_log_time": 0.0, "logged_frames": 0}
    relay = JoystickRelay(joy_socket) if joy_socket else None
    sensors = (SensorRelay(lidar_socket, oak_socket, vesc_socket, command_timeout)
               if (lidar_socket or oak_socket or vesc_socket) else None)

    @web.middleware
    async def unity_compatibility(request, handler):
        # This project's Unity plugin advertises EIO=4 in its URL but sends
        # Engine.IO 3 / Socket.IO 2-style traffic (client PING; no CONNECT).
        # Translate just that query flag; Unity files need no modification.
        if (request.path.startswith("/socket.io/")
                and request.query.get("transport") == "websocket"
                and request.query.get("EIO") == "4"):
            query = dict(request.query)
            query["EIO"] = "3"
            request = request.clone(rel_url=request.rel_url.with_query(query))
        return await handler(request)

    app = web.Application(middlewares=[unity_compatibility],
                          client_max_size=4 * 1024 * 1024)
    sio.attach(app)

    @sio.event
    async def connect(sid, environ):
        state["clients"].add(sid)
        LOG.info("Unity connected: %s", sid)

    @sio.event
    async def disconnect(sid):
        state["clients"].discard(sid)
        LOG.info("Unity disconnected: %s", sid)

    @sio.on("Bridge")
    async def bridge(sid, data):
        if not isinstance(data, dict) or not all(isinstance(k, str) for k in data):
            LOG.warning("Ignored Bridge payload: expected a JSON object")
            return {"ok": False, "error": "Bridge data must be a JSON object"}
        state["received_frames"] += 1
        state["last_received_unix"] = time.time()
        state["latest_keys"] = sorted(data)
        if relay:
            relay.forward(data)
        if sensors:
            await sensors.forward(data)
        now = time.monotonic()
        # Decode images/scans once per diagnostic interval, not every frame.
        if now - state["last_summary_time"] >= log_interval:
            state["latest_summary"] = summarize(data)
            state["last_summary_time"] = now
            elapsed = now - state["last_log_time"] if state["last_log_time"] else 0
            hz = ((state["received_frames"] - state["logged_frames"]) / elapsed
                  if elapsed else 0.0)
            LOG.info("Bridge frames=%d rate=%.1f Hz sensors=%s",
                     state["received_frames"], hz,
                     json.dumps(state["latest_summary"], ensure_ascii=False))
            if sensors:
                status = sensors.status()
                LOG.info("Sensor nodes=%s commands=%s",
                         {name: ("connected" if ch["connected"] else "absent")
                          for name, ch in status["channels"].items()},
                         json.dumps(status["commands"]))
            state["last_log_time"] = now
            state["logged_frames"] = state["received_frames"]
        await sio.emit("Bridge", build_reply(data, sensors.command if sensors else None), room=sid)
        return {"ok": True}

    async def health(request):
        return web.json_response({
            "status": "ready",
            "mode": "receive-and-reply" if sensors else "receive-and-neutral-reply",
            "connected_clients": len(state["clients"]),
            "received_frames": state["received_frames"],
            "last_received_unix": state["last_received_unix"],
            "latest_keys": state["latest_keys"],
            "latest_summary": state["latest_summary"],
            "joystick_relay": relay.status() if relay else {"enabled": False},
            "sensor_relay": sensors.status() if sensors else {"enabled": False},
        })

    async def cleanup(application):
        if relay:
            relay.close()
        if sensors:
            await sensors.close()

    app.router.add_get("/health", health)
    app.router.add_get("/", health)
    app.on_cleanup.append(cleanup)
    return app


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=4567)
    parser.add_argument("--log-interval", type=float, default=1.0)
    parser.add_argument("--joy-socket", default=DEFAULT_JOY_SOCKET,
                        help="local Unix socket of sim_joystick; empty string disables forwarding")
    parser.add_argument("--lidar-socket", default=DEFAULT_LIDAR_SOCKET,
                        help="local Unix socket of sim_lidar; empty string disables forwarding")
    parser.add_argument("--oak-socket", default=DEFAULT_OAK_SOCKET,
                        help="local Unix socket of sim_oak; empty string disables forwarding")
    parser.add_argument("--vesc-socket", default=DEFAULT_VESC_SOCKET,
                        help="local Unix socket of sim_vesc; empty string disables forwarding")
    parser.add_argument("--command-timeout", type=float, default=0.5,
                        help="seconds after which a stale VESC command is replaced by 0/0")
    args = parser.parse_args()
    if not 1 <= args.port <= 65535 or args.log_interval <= 0 or args.command_timeout <= 0:
        parser.error("port must be 1..65535; log interval and command timeout must be positive")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    logging.getLogger("aiohttp.access").setLevel(logging.WARNING)
    # Legacy protocol packages otherwise inherit root INFO and print every
    # packet, including entire Base64 camera images.
    logging.getLogger("engineio.server").setLevel(logging.WARNING)
    logging.getLogger("socketio.server").setLevel(logging.WARNING)
    LOG.info("AutoDRIVE receiver: %s:%d (PID %d); joystick, LiDAR, OAK and VESC forwarded "
             "to separate ROS nodes", args.host, args.port, os.getpid())
    web.run_app(create_app(args.log_interval, args.joy_socket, args.lidar_socket,
                           args.oak_socket, args.vesc_socket, args.command_timeout),
                host=args.host, port=args.port)


if __name__ == "__main__":
    main()
