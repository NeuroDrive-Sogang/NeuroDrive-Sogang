#!/usr/bin/env python3
"""End-to-end Unity Socket.IO -> Unix socket -> ROS Joy integration check."""
import base64
import json
import os
from pathlib import Path
import socket
import struct
import subprocess
import sys
import tempfile
import time
import unittest
import urllib.request

# Keep test messages separate from the real controller's domain/topic/socket.
os.environ['ROS_DOMAIN_ID'] = '92'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import rclpy
from rclpy.node import Node
from rclpy.qos import ReliabilityPolicy, DurabilityPolicy
from sensor_msgs.msg import Joy
from f1tenth_sim_joystick.input_state import parse_packet, effective_input

PROJECT = Path(__file__).resolve().parent.parent
TOPIC = '/test_sim_joy'


class UnityWireClient:
    """The Unity plugin sends events directly, without a Socket.IO CONNECT."""
    def __init__(self, port):
        self.socket = socket.create_connection(('127.0.0.1', port), timeout=3)
        self.stream = self.socket.makefile('rb')
        key = base64.b64encode(os.urandom(16)).decode()
        request = (f'GET /socket.io/?EIO=4&transport=websocket HTTP/1.1\r\n'
                   f'Host: 127.0.0.1:{port}\r\nUpgrade: websocket\r\n'
                   f'Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\n'
                   'Sec-WebSocket-Version: 13\r\n\r\n')
        self.socket.sendall(request.encode())
        status = self.stream.readline().decode()
        if '101' not in status:
            raise RuntimeError(status)
        while self.stream.readline() not in (b'\r\n', b''):
            pass
        opening = [self.receive(), self.receive()]
        if not any(p.startswith('0{') for p in opening) or '40' not in opening:
            raise RuntimeError(f'Unexpected handshake: {opening}')

    def receive(self):
        head = self.stream.read(2)
        if len(head) != 2:
            raise RuntimeError('WebSocket closed')
        size = head[1] & 127
        if size == 126:
            size = struct.unpack('!H', self.stream.read(2))[0]
        elif size == 127:
            size = struct.unpack('!Q', self.stream.read(8))[0]
        return self.stream.read(size).decode()

    def send_bridge(self, payload):
        raw = ('42' + json.dumps(['Bridge', payload])).encode()
        mask = os.urandom(4)
        header = bytes([0x81, 0x80 | len(raw)]) if len(raw) < 126 else (
            bytes([0x81, 0x80 | 126]) + struct.pack('!H', len(raw)))
        body = bytes(v ^ mask[i % 4] for i, v in enumerate(raw))
        self.socket.sendall(header + mask + body)
        reply = self.receive()
        if not reply.startswith('42["Bridge"'):
            raise RuntimeError(f'Unexpected reply: {reply}')

    def close(self):
        self.stream.close()
        self.socket.close()


class InputValidationTest(unittest.TestCase):
    def test_invalid_axes_rejected_and_inactive_or_stale_neutralizes_buttons(self):
        packet = {'vehicle_id': 1, 'axes': '0 1 1',
                  'buttons': '0 0 0 0 0 0 0 0 1 1',
                  'active': '1', 'received_monotonic': 10.0}
        state = parse_packet(packet, 1)
        self.assertEqual(effective_input(state, 10.05, 0.15)[1][8:10], (1, 1))
        axes, buttons, status = effective_input(state, 10.2, 0.15)
        self.assertEqual((axes[1], axes[2], buttons[8], buttons[9], status), (0, 0, 0, 0, 'stale'))
        packet['active'] = '0'
        state = parse_packet(packet, 1)
        self.assertEqual(state.buttons[8:10], (0, 0))
        packet.update(active='1', axes='0 nan 1')
        with self.assertRaises(ValueError):
            parse_packet(packet, 1)


class RosPipelineTest(unittest.TestCase):
    def test_unity_payload_reaches_joy_and_disconnect_clears_input(self):
        with tempfile.TemporaryDirectory(prefix='f1tenth-joy-test-') as folder:
            folder = Path(folder)
            ipc = folder / 'joy.sock'
            with socket.socket() as reserve:
                reserve.bind(('127.0.0.1', 0))
                port = reserve.getsockname()[1]
            node_exe = PROJECT / 'f1tenth_ws/install_sim/f1tenth_sim_joystick/lib/f1tenth_sim_joystick/sim_joystick'
            ros_log = (folder / 'ros.log').open('w+')
            bridge_log = (folder / 'bridge.log').open('w+')
            processes = []
            wire = None
            subscriber_node = None
            rclpy.init()
            try:
                processes.append(subprocess.Popen([
                    str(node_exe), '--ros-args', '-p', f'socket_path:={ipc}',
                    '-p', f'topic_name:={TOPIC}'], stdout=ros_log, stderr=subprocess.STDOUT))
                processes.append(subprocess.Popen([
                    str(PROJECT / '.venv-autodrive-socketio/bin/python'), '-u',
                    str(PROJECT / 'sim_bridge/receiver.py'), '--port', str(port),
                    '--joy-socket', str(ipc), '--lidar-socket', '', '--oak-socket', '',
                    '--vesc-socket', ''], stdout=bridge_log, stderr=subprocess.STDOUT))
                deadline = time.monotonic() + 8
                while time.monotonic() < deadline:
                    try:
                        with urllib.request.urlopen(f'http://127.0.0.1:{port}/health', timeout=0.2):
                            if ipc.exists():
                                break
                    except OSError:
                        pass
                    time.sleep(0.05)
                else:
                    self.fail('ROS node or Socket.IO server failed to start')

                received = []
                subscriber_node = Node('joystick_integration_check')
                subscription = subscriber_node.create_subscription(Joy, TOPIC, received.append, 10)

                def wait_message(predicate, timeout=5, feed=None):
                    start = len(received)
                    deadline = time.monotonic() + timeout
                    last_feed = 0.0
                    while time.monotonic() < deadline:
                        if feed and time.monotonic() - last_feed > 0.04:
                            wire.send_bridge(feed)
                            last_feed = time.monotonic()
                        rclpy.spin_once(subscriber_node, timeout_sec=0.02)
                        matches = [m for m in received[start:] if predicate(m)]
                        if matches:
                            return matches[-1]
                    self.fail('Expected ROS Joy message was not received')

                initial = wait_message(lambda m: m.axes[1] == 0 and m.buttons[8] == 0)
                self.assertEqual((len(initial.axes), len(initial.buttons)), (8, 24))
                self.assertEqual(initial.header.frame_id, 'joy')
                self.assertGreater(initial.header.stamp.sec, 0)
                endpoints = subscriber_node.get_publishers_info_by_topic(TOPIC)
                self.assertEqual(endpoints[0].qos_profile.reliability, ReliabilityPolicy.RELIABLE)
                self.assertEqual(endpoints[0].qos_profile.durability, DurabilityPolicy.VOLATILE)

                wire = UnityWireClient(port)
                payload = {'V1 Joystick Axes': '0 1.0000 1.0000',
                           'V1 Joystick Buttons': '0 0 0 0 0 0 0 0 1 1',
                           'V1 Joystick Active': '1', 'V1 Joystick Source': 'keyboard'}
                active = wait_message(lambda m: m.axes[1] == 1 and m.axes[2] == 1
                                      and m.buttons[8] == 1 and m.buttons[9] == 1, feed=payload)
                self.assertEqual(list(active.axes[4:6]), [1.0, 1.0])
                self.assertEqual(len(active.buttons), 24)
                payload['V1 Joystick Active'] = '0'
                wait_message(lambda m: m.axes[1] == 0 and m.axes[2] == 0
                             and m.buttons[8] == 0 and m.buttons[9] == 0, feed=payload)
                payload['V1 Joystick Active'] = '1'
                wait_message(lambda m: m.buttons[8] == 1 and m.buttons[9] == 1, feed=payload)
                wire.close()
                wire = None
                wait_message(lambda m: m.axes[1] == 0 and m.axes[2] == 0
                             and m.buttons[8] == 0 and m.buttons[9] == 0, timeout=2)
                with urllib.request.urlopen(f'http://127.0.0.1:{port}/health') as response:
                    status = json.load(response)
                self.assertGreaterEqual(status['joystick_relay']['forwarded_packets'], 3)
                print('Verified: Unity Bridge -> IPC -> ROS Joy; original layout, QoS, focus-loss and stale-input neutralization.')
            finally:
                if wire:
                    wire.close()
                if subscriber_node:
                    subscriber_node.destroy_node()
                rclpy.try_shutdown()
                for process in processes:
                    process.terminate()
                for process in processes:
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                for log in (ros_log, bridge_log):
                    log.flush()
                    if any(p.returncode not in (0, -15) for p in processes):
                        log.seek(0)
                        print(log.read(), file=sys.stderr)
                    log.close()


if __name__ == '__main__':
    unittest.main(verbosity=2)
