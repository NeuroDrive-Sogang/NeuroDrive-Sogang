#!/usr/bin/env python3
"""End-to-end Unity Socket.IO -> receiver -> sim_lidar/sim_oak/sim_vesc -> ROS check.

Starts the real receiver and the three nodes on an isolated ROS domain, feeds
Unity-format Bridge payloads, and verifies that the published messages match
the layout recorded in sensor_bags/ (frame ids, sample counts, units, axes,
ERPM conversion) and that controller commands reach the Bridge reply.
"""
import base64
import gzip
import json
import math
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

os.environ['ROS_DOMAIN_ID'] = '92'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu, LaserScan
from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped

PROJECT = Path(__file__).resolve().parent.parent
NODES = PROJECT / 'f1tenth_ws/install_sim/f1tenth_sim_sensors/lib/f1tenth_sim_sensors'
NS = '/test_sim'


class UnityWireClient:
    """The Unity plugin sends events directly, without a Socket.IO CONNECT."""

    def __init__(self, port):
        self.socket = socket.create_connection(('127.0.0.1', port), timeout=5)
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
        if len(raw) < 126:
            header = bytes([0x81, 0x80 | len(raw)])
        elif len(raw) < 65536:
            header = bytes([0x81, 0x80 | 126]) + struct.pack('!H', len(raw))
        else:
            header = bytes([0x81, 0x80 | 127]) + struct.pack('!Q', len(raw))
        body = bytes(v ^ mask[i % 4] for i, v in enumerate(raw))
        self.socket.sendall(header + mask + body)
        reply = self.receive()
        if not reply.startswith('42["Bridge"'):
            raise RuntimeError(f'Unexpected reply: {reply}')
        return json.loads(reply[2:])[1]

    def close(self):
        self.stream.close()
        self.socket.close()


def unity_array(values):
    return base64.b64encode(gzip.compress('\n'.join(values).encode())).decode()


def unity_payload(jpeg_b64, speed=1.0):
    ranges = ['2.5'] * 721           # -90..90 deg at 0.25 deg; sample 360 = straight ahead
    ranges[360] = 'inf'              # a miss straight ahead
    ranges[0] = '0.9'                # right side (-90 deg)
    ranges[720] = '1.1'              # left side (+90 deg)
    return {
        'V1 Throttle': '0.1000', 'V1 Steering': '0.0000',
        'V1 Encoder Ticks': '100 100', 'V1 Encoder Angles': '0.3 0.3',
        'V1 Position': '0 0 0',
        'V1 Orientation Quaternion': '0 0 0 1', 'V1 Orientation Euler Angles': '0 0 0',
        'V1 Linear Velocity': f'{speed:.4f} 0.0000 0.0000',
        'V1 Angular Velocity': '0.0000 0.0000 0.3000',      # CCW yaw 0.3 rad/s
        'V1 Linear Acceleration': '0.5000 0.0000 0.0000',   # forward 0.5 m/s^2 (no gravity)
        'V1 LIDAR Scan Rate': '30.0000',
        'V1 LIDAR Angular Range': '-90 90 0.25',
        'V1 LIDAR Linear Range': '0.06 50',
        'V1 LIDAR Range Array': unity_array(ranges),
        'V1 Front Camera Image': jpeg_b64,
        'V1 Joystick Axes': '0 0.0000 0.0000', 'V1 Joystick Buttons': '0 0 0 0 0 0 0 0 0 0',
        'V1 Joystick Active': '0', 'V1 Joystick Source': 'keyboard',
    }


def make_jpeg(width, height):
    import cv2
    image = np.zeros((height, width, 3), dtype=np.uint8)
    image[:, :, 1] = np.linspace(0, 255, width, dtype=np.uint8)[None, :]
    ok, encoded = cv2.imencode('.jpg', image, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
    assert ok
    return base64.b64encode(encoded.tobytes()).decode()


class SensorPipelineTest(unittest.TestCase):
    def test_unity_payload_reaches_recorded_layout_topics(self):
        with tempfile.TemporaryDirectory(prefix='f1tenth-sensors-test-') as folder:
            folder = Path(folder)
            sockets = {name: folder / f'{name}.sock' for name in ('lidar', 'oak', 'vesc')}
            with socket.socket() as reserve:
                reserve.bind(('127.0.0.1', 0))
                port = reserve.getsockname()[1]
            logs = {name: (folder / f'{name}.log').open('w+') for name in ('lidar', 'oak', 'vesc', 'bridge')}
            processes = []
            wire = None
            sub = None
            rclpy.init()
            try:
                processes.append(subprocess.Popen([
                    str(NODES / 'sim_lidar'), '--ros-args', '-p', f'socket_path:={sockets["lidar"]}',
                    '-p', f'topic_name:={NS}/scan'], stdout=logs['lidar'], stderr=subprocess.STDOUT))
                processes.append(subprocess.Popen([
                    str(NODES / 'sim_oak'), '--ros-args', '-p', f'socket_path:={sockets["oak"]}',
                    '-p', f'imu_topic:={NS}/oak/imu/data', '-p', f'image_topic:={NS}/oak/rgb/image_raw',
                    '-p', f'camera_info_topic:={NS}/oak/rgb/camera_info'],
                    stdout=logs['oak'], stderr=subprocess.STDOUT))
                processes.append(subprocess.Popen([
                    str(NODES / 'sim_vesc'), '--ros-args', '-p', f'socket_path:={sockets["vesc"]}',
                    '-r', f'__ns:={NS}', '-p', 'state_rate_hz:=20.0'],
                    stdout=logs['vesc'], stderr=subprocess.STDOUT))
                processes.append(subprocess.Popen([
                    str(PROJECT / '.venv-autodrive-socketio/bin/python'), '-u',
                    str(PROJECT / 'sim_bridge/receiver.py'), '--port', str(port),
                    '--joy-socket', '', '--lidar-socket', str(sockets['lidar']),
                    '--oak-socket', str(sockets['oak']), '--vesc-socket', str(sockets['vesc']),
                    '--command-timeout', '0.5'], stdout=logs['bridge'], stderr=subprocess.STDOUT))
                deadline = time.monotonic() + 15
                while time.monotonic() < deadline:
                    try:
                        with urllib.request.urlopen(f'http://127.0.0.1:{port}/health', timeout=0.2):
                            if all(p.exists() for p in sockets.values()):
                                break
                    except OSError:
                        pass
                    time.sleep(0.05)
                else:
                    self.fail('ROS nodes or Socket.IO server failed to start')

                received = {key: [] for key in ('scan', 'imu', 'jpeg', 'raw', 'info', 'vesc')}
                sub = Node('sensor_integration_check')
                sub.create_subscription(LaserScan, f'{NS}/scan', received['scan'].append, 10)
                sub.create_subscription(Imu, f'{NS}/oak/imu/data', received['imu'].append, 10)
                sub.create_subscription(CompressedImage, f'{NS}/oak/rgb/image_raw/compressed', received['jpeg'].append, 10)
                sub.create_subscription(Image, f'{NS}/oak/rgb/image_raw', received['raw'].append, 10)
                sub.create_subscription(CameraInfo, f'{NS}/oak/rgb/camera_info', received['info'].append, 10)
                sub.create_subscription(VescStateStamped, f'{NS}/sensors/core', received['vesc'].append, 10)
                duty_pub = sub.create_publisher(Float64, f'{NS}/commands/motor/duty_cycle', 10)
                servo_pub = sub.create_publisher(Float64, f'{NS}/commands/servo/position', 10)

                wire = UnityWireClient(port)
                payload = unity_payload(make_jpeg(1280, 720))
                replies = []

                def pump(seconds, commands=None):
                    end = time.monotonic() + seconds
                    while time.monotonic() < end:
                        if commands:
                            for publisher, value in commands:
                                message = Float64()
                                message.data = value
                                publisher.publish(message)
                        replies.append(wire.send_bridge(payload))
                        rclpy.spin_once(sub, timeout_sec=0.02)

                def wait_for(key, count=1, timeout=8, commands=None):
                    end = time.monotonic() + timeout
                    while time.monotonic() < end and len(received[key]) < count:
                        pump(0.05, commands)
                    self.assertGreaterEqual(len(received[key]), count, f'no {key} message received')
                    return received[key][-1]

                # ---- LiDAR: recorded SLLIDAR T1 layout ----
                scan = wait_for('scan')
                self.assertEqual(scan.header.frame_id, 'laser')
                self.assertEqual(len(scan.ranges), 2160)
                self.assertEqual(len(scan.intensities), 2160)
                self.assertAlmostEqual(scan.angle_min, -math.pi, places=6)
                self.assertAlmostEqual(scan.angle_max, math.pi, places=6)
                self.assertAlmostEqual(scan.angle_increment, 2 * math.pi / 2159, places=7)
                self.assertAlmostEqual(scan.range_min, 0.05, places=6)
                self.assertAlmostEqual(scan.range_max, 40.0, places=6)
                self.assertAlmostEqual(scan.scan_time, 1 / 30.0, places=6)
                self.assertAlmostEqual(scan.time_increment, scan.scan_time / 2159, places=9)
                self.assertTrue(math.isinf(scan.ranges[0]))          # straight ahead (raw -pi) was a miss
                self.assertAlmostEqual(scan.ranges[3], 2.5, places=5)
                self.assertTrue(math.isinf(scan.ranges[1080]))       # raw 0 = rear, hidden by the mount
                self.assertAlmostEqual(scan.ranges[540], 1.1, places=5)   # raw -90 deg = vehicle left
                self.assertAlmostEqual(scan.ranges[1619], 0.9, places=5)  # raw +90 deg = vehicle right
                self.assertEqual(scan.intensities[3], 47.0)
                self.assertEqual(scan.intensities[1080], 0.0)
                inf_count = sum(1 for r in scan.ranges if math.isinf(r))
                self.assertGreater(inf_count, 2160 * 0.4)            # rear half + blind sector

                # ---- OAK IMU: recorded axes, identity orientation, zero covariance ----
                imu = wait_for('imu')
                self.assertEqual(imu.header.frame_id, 'oak_imu_frame')
                self.assertEqual((imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w),
                                 (0.0, 0.0, 0.0, 1.0))
                self.assertAlmostEqual(imu.angular_velocity.y, -0.3, places=6)   # yaw = -(gyro_y - bias)
                self.assertAlmostEqual(imu.linear_acceleration.y, -9.81, places=6)
                self.assertAlmostEqual(imu.linear_acceleration.z, -0.5, places=6)
                self.assertAlmostEqual(imu.linear_acceleration.x, 0.0, places=6)
                self.assertEqual(list(imu.orientation_covariance), [0.0] * 9)

                # ---- OAK camera: compressed + raw + camera_info with shared stamps ----
                jpeg = wait_for('jpeg')
                self.assertEqual(jpeg.header.frame_id, 'oak_rgb_camera_optical_frame')
                self.assertEqual(jpeg.format, 'bgr8; jpeg compressed bgr8')
                self.assertEqual(bytes(jpeg.data[:2]), b'\xff\xd8')
                info = wait_for('info')
                self.assertEqual((info.width, info.height), (1280, 720))
                self.assertEqual(info.distortion_model, 'rational_polynomial')
                self.assertAlmostEqual(info.k[0], 908.9055786132812)
                self.assertEqual(len(info.d), 8)
                stamps = {(m.header.stamp.sec, m.header.stamp.nanosec) for m in received['jpeg']}
                self.assertIn((info.header.stamp.sec, info.header.stamp.nanosec), stamps)
                raw = wait_for('raw')
                self.assertEqual((raw.width, raw.height, raw.encoding, raw.step), (1280, 720, 'bgr8', 3840))
                self.assertEqual(len(raw.data), 1280 * 720 * 3)

                # ---- VESC: recorded VescStateStamped layout and ERPM conversion ----
                state = wait_for('vesc')
                self.assertEqual(state.header.frame_id, '')
                self.assertEqual(state.state.voltage_input, 12.2)
                self.assertEqual(state.state.controller_id, 19)
                self.assertEqual(state.state.fault_code, 0)
                self.assertAlmostEqual(state.state.speed, 4614.0)      # 1.0 m/s * 4614
                self.assertEqual(state.state.duty_cycle, 0.0)
                self.assertEqual(replies[-1]['V1 Throttle'], '0.0000')

                # ---- A static scene still streams (real sensors do not stop) ----
                scans_before, jpegs_before, infos_before = (len(received['scan']), len(received['jpeg']),
                                                            len(received['info']))
                pump(0.6)
                self.assertGreaterEqual(len(received['scan']) - scans_before, 4)
                self.assertGreaterEqual(len(received['jpeg']) - jpegs_before, 4)
                self.assertGreaterEqual(len(received['info']) - infos_before, 4)
                stamps = [(m.header.stamp.sec, m.header.stamp.nanosec) for m in received['scan']]
                self.assertEqual(stamps, sorted(stamps))
                self.assertEqual(len(set(stamps)), len(stamps))   # V14.7 rejects duplicate stamps

                # ---- Controller command -> Unity reply ----
                commands = [(duty_pub, 0.09), (servo_pub, 0.455 - 0.455 * 0.5)]   # V14.7: half left
                deadline = time.monotonic() + 8
                while time.monotonic() < deadline and replies[-1]['V1 Steering'] != '0.5000':
                    pump(0.05, commands)
                self.assertEqual(replies[-1]['V1 Steering'], '0.5000')
                throttle = float(replies[-1]['V1 Throttle'])     # real-car acceleration in Unity torque units
                self.assertGreater(throttle, 0.0)
                self.assertLessEqual(throttle, 1.0)
                state = wait_for('vesc', len(received['vesc']) + 2, commands=commands)
                self.assertEqual(state.state.duty_cycle, 0.09)
                self.assertGreater(state.state.displacement, 0)
                self.assertGreater(state.state.current_motor, 0.0)

                # ---- Command timeout: motor released like the VESC firmware ----
                before = len(received['vesc'])
                pump(1.3)
                self.assertEqual(replies[-1]['V1 Throttle'], '0.0000')
                self.assertEqual(received['vesc'][-1].state.duty_cycle, 0.0)
                self.assertGreater(len(received['vesc']), before)

                for key in ('scan', 'imu', 'jpeg', 'vesc'):
                    info_list = sub.get_publishers_info_by_topic(
                        {'scan': f'{NS}/scan', 'imu': f'{NS}/oak/imu/data',
                         'jpeg': f'{NS}/oak/rgb/image_raw/compressed', 'vesc': f'{NS}/sensors/core'}[key])
                    self.assertEqual(info_list[0].qos_profile.reliability, ReliabilityPolicy.RELIABLE)
                    self.assertEqual(info_list[0].qos_profile.durability, DurabilityPolicy.VOLATILE)
                with urllib.request.urlopen(f'http://127.0.0.1:{port}/health') as response:
                    status = json.load(response)
                for name in ('lidar', 'oak', 'vesc'):
                    self.assertTrue(status['sensor_relay']['channels'][name]['connected'])
                print('Verified: Unity Bridge -> receiver -> sim_lidar/sim_oak/sim_vesc -> ROS; '
                      'recorded layouts, axes, ERPM, QoS and command round trip.')
            finally:
                if wire:
                    wire.close()
                if sub:
                    sub.destroy_node()
                rclpy.try_shutdown()
                for process in processes:
                    process.terminate()
                for process in processes:
                    try:
                        process.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait()
                for name, log in logs.items():
                    log.flush()
                    if any(p.returncode not in (0, -15) for p in processes):
                        log.seek(0)
                        print(f'--- {name} log ---\n{log.read()}', file=sys.stderr)
                    log.close()


if __name__ == '__main__':
    unittest.main(verbosity=2)
