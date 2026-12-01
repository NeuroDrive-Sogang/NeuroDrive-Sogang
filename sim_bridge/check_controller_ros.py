#!/usr/bin/env python3
"""Full-chain check of the 1112 driving release in the simulator, without Unity or hardware.

  fake Unity (Bridge ping-pong at `frame_hz`; a straight lane seen by the Unity bridge camera,
  a straight LiDAR corridor (walls 0.6 m left/right, open ahead), and the car's speed response from
  the duty command - vesc_model.py: dv/dt = (duty * erpm_per_duty / speed_to_erpm_gain - v) / tau,
  the recorded response the Unity setup is tuned to reproduce)
    -> receiver.py -> sim_joystick / sim_lidar / sim_oak / sim_vesc (sim_sensors.yaml)
    -> hybrid_drive confirmed40 (hybrid_confirmed_sim.launch.py: the release's run_node.py roles)
    -> /commands/* -> sim_vesc -> receiver -> Bridge reply (Throttle/Steering) -> plant

Buttons 8+9 are held after 2 s (AUTO). Domain 92, temporary sockets, random port. Prints the rate
and age (ROS receive time - header.stamp) of every input next to the car's values and exits non-zero
if a sensor is off, the release did not start with its verified config, or it did not drive.

    check_controller_ros.py [seconds=20] [unity_frame_hz=60]      (use check_controller.sh)
"""
import base64
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import tempfile
import threading
import time
import urllib.request

os.environ['ROS_DOMAIN_ID'] = '92'
os.environ['ROS_LOCALHOST_ONLY'] = '1'

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, Imu, Joy, LaserScan
from std_msgs.msg import Float64, String
from vesc_msgs.msg import VescStateStamped
from ament_index_python.packages import get_package_share_directory
from f1tenth_sim_sensors.camera_model import PinholeCamera
from f1tenth_sim_sensors.vesc_model import VescParams

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_sensors_ros import UnityWireClient, unity_array  # noqa: E402

BRIDGE = Path(__file__).resolve().parent
PROJECT = BRIDGE.parent
INSTALL = PROJECT / 'f1tenth_ws/install_sim'
SENSOR_NODES = INSTALL / 'f1tenth_sim_sensors/lib/f1tenth_sim_sensors'
JOY_NODE = INSTALL / 'f1tenth_sim_joystick/lib/f1tenth_sim_joystick/sim_joystick'
CONFIG_ID = '4bc206a296f9f0b8'                                       # 1112 confirmed40
RELIABLE10 = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE)
BEST10 = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

# Car: rate (Hz) and age (ms, arrival - header.stamp). /scan at 40 Hz is the 1112 setting; its age is
# assumed (one sweep + 0.3 ms as in the 30 Hz bag), the rest from the drive30s bags / oak_nn_eval.
REAL = {
    '/scan': (40.0, 25.3),
    '/oak/rgb/image_raw/compressed': (30.0, 64.5),
    '/oak/imu/data': (250.0, 10.6),
    '/oak/nn/lane_mask': (20.7, 160.0),
    '/sensors/core': (5.2, 0.4),
    '/joy': (46.5, 0.3),
}
# allowed deviation (rate Hz, age ms). Not checked: IMU rate (one sample per Unity frame) and
# /sensors/core rate (sim_vesc state_interval_file '' = fixed 50 Hz, see sim_sensors.yaml).
TOLERANCE = {'/scan': (3.5, 5.0), '/oak/rgb/image_raw/compressed': (2.0, 5.0), '/oak/nn/lane_mask': (1.5, 5.0),
             '/joy': (8.0, 5.0)}
UNITY_CAM = dict(height_m=0.18, pitch_deg=6.95, forward_m=0.2785)   # sim_sensors.yaml bridge camera
CORRIDOR_HALF_M = 0.6


def road_jpegs(variants=4, tape_m=0.05, half_lane_m=0.31):
    """Unity bridge camera frames (FOV 60, 1280x720) of a straight lane: grey floor, 5 cm white tape."""
    cam = PinholeCamera.from_vertical_fov(60.0, 1280, 720, **UNITY_CAM)
    u, v = np.meshgrid(np.arange(1280, dtype=np.float64), np.arange(720, dtype=np.float64))
    floor = cam.pixel_rays(u.ravel(), v.ravel())[:, 2] < -1e-6
    pts = cam.ground_points(u.ravel(), v.ravel())
    x, y = pts[:, 0], pts[:, 1]
    tape = floor & (x > 0.3) & (x < 12.0) & (np.abs(np.abs(y) - half_lane_m) < tape_m / 2)
    base = np.full((720 * 1280, 3), 200, np.uint8)
    base[floor] = (62, 62, 62)
    base[tape] = (245, 245, 245)
    base = base.reshape(720, 1280, 3)
    rng = np.random.default_rng(0)
    out = []
    for _ in range(variants):
        img = cv2.add(base, rng.integers(0, 4, size=(720, 1280, 1), dtype=np.uint8).repeat(3, axis=2))
        ok, enc = cv2.imencode('.jpg', img, [int(cv2.IMWRITE_JPEG_QUALITY), 75])
        assert ok
        out.append(base64.b64encode(enc.tobytes()).decode())
    return out


def corridor_arrays():
    """Unity LiDAR -90..90 deg at 0.25 deg (-90 = right): walls CORRIDOR_HALF_M left/right, open ahead."""
    out = []
    for jitter in (0.0, 0.003):
        ranges = []
        for k in range(721):
            s = abs(math.sin(math.radians(-90.0 + 0.25 * k)))
            r = (CORRIDOR_HALF_M + jitter) / s if s > 1e-6 else 49.0
            ranges.append(f'{min(r, 49.0):.4f}')
        out.append(unity_array(ranges))
    return out


class Monitor(Node):
    TOPICS = {'/scan': LaserScan, '/oak/rgb/image_raw/compressed': CompressedImage, '/oak/imu/data': Imu,
              '/oak/nn/lane_mask': Image, '/sensors/core': VescStateStamped, '/joy': Joy}

    def __init__(self):
        super().__init__('hybrid_confirmed_bench')
        self.lock = threading.Lock()
        self.recv = {k: [] for k in list(self.TOPICS) + ['/commands/servo/position', '/commands/motor/duty_cycle']}
        self.age = {k: [] for k in self.recv}
        self.servo, self.duty, self.scan_len = [], [], []
        self.last = {'/hybrid_drive/state': None, '/hybrid_drive/applied': None}
        self.counts = {k: 0 for k in self.last}
        self.phases = []                      # (time, auto, phase, fault) whenever it changes
        self.bev, self.bev_count = None, 0    # last 1112 BEV image (/oak/bev/image_raw, bgr8)
        self.create_subscription(Image, '/oak/bev/image_raw', self._bev, BEST10)
        for topic, typ in self.TOPICS.items():
            self.create_subscription(typ, topic, (lambda t: lambda m: self._stamped(t, m))(topic), RELIABLE10)
        self.create_subscription(Float64, '/commands/servo/position', lambda m: self._cmd('/commands/servo/position', self.servo, m), RELIABLE10)
        self.create_subscription(Float64, '/commands/motor/duty_cycle', lambda m: self._cmd('/commands/motor/duty_cycle', self.duty, m), RELIABLE10)
        for topic in self.last:
            self.create_subscription(String, topic, (lambda t: lambda m: self._json(t, m))(topic), BEST10)

    def _stamped(self, topic, msg):
        now_ns = self.get_clock().now().nanoseconds
        st = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        with self.lock:
            self.recv[topic].append(time.monotonic())
            if st > 0:
                self.age[topic].append((now_ns - st) / 1e6)
            if topic == '/scan':
                self.scan_len.append(len(msg.ranges))

    def _cmd(self, topic, store, msg):
        with self.lock:
            now = time.monotonic()
            self.recv[topic].append(now)
            store.append((now, float(msg.data)))

    def _json(self, topic, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            data = msg.data[:200]
        with self.lock:
            self.last[topic] = data
            self.counts[topic] += 1
            if topic == '/hybrid_drive/state' and isinstance(data, dict):
                key = (bool(data.get('auto')), data.get('phase'), data.get('fault'))
                if not self.phases or self.phases[-1][1:] != key:
                    self.phases.append((time.monotonic(),) + key)

    def _bev(self, msg):
        img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
        with self.lock:
            self.bev = img.reshape(msg.height, msg.width, 3).copy()
            self.bev_count += 1

    def latest_duty(self):
        with self.lock:
            return self.duty[-1][1] if self.duty else 0.0


BEV_PPM = 100                                                       # 1112 BEV: X 0..3 m (front axle), Y +-1 m


def tape_positions(bev, x_m):
    """Lateral positions (m, left +) of bright tape across the BEV row at x_m ahead of the front axle."""
    row = int(round((3.0 - x_m) * BEV_PPM))
    gray = bev[max(0, row - 2):row + 3].mean(axis=(0, 2))
    cols = np.nonzero(gray > 170)[0]
    if not len(cols):
        return []
    groups = np.split(cols, np.nonzero(np.diff(cols) > 3)[0] + 1)
    return sorted(round(1.0 - (g.mean() + 0.5) / BEV_PPM, 3) for g in groups)


def rate(times):
    t = np.asarray(times, dtype=float)
    return round(float((len(t) - 1) / (t[-1] - t[0])), 1) if len(t) > 2 else None


def med(values):
    return round(float(np.median(values)), 1) if len(values) else None


def wait_health(port, sockets, timeout=20):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        try:
            with urllib.request.urlopen(f'http://127.0.0.1:{port}/health', timeout=0.2):
                if all(p.exists() for p in sockets):
                    return True
        except OSError:
            pass
        time.sleep(0.05)
    return False


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
    frame_hz = float(sys.argv[2]) if len(sys.argv) > 2 else 60.0
    sensors_config = Path(get_package_share_directory('f1tenth_sim_sensors')) / 'config' / 'sim_sensors.yaml'
    jpegs, lidars = road_jpegs(), corridor_arrays()

    with tempfile.TemporaryDirectory(prefix='f1tenth-hybrid-bench-') as folder:
        folder = Path(folder)
        sockets = {n: folder / f'{n}.sock' for n in ('joystick', 'lidar', 'oak', 'vesc')}
        with socket.socket() as reserve:
            reserve.bind(('127.0.0.1', 0))
            port = reserve.getsockname()[1]
        logs = {n: (folder / f'{n}.log').open('w+') for n in ('joystick', 'lidar', 'oak', 'vesc', 'bridge', 'launch', 'bev')}
        env = dict(os.environ)
        procs, launch, wire, monitor = [], None, None, None
        rclpy.init()
        try:
            def start(args, log):
                procs.append(subprocess.Popen(args, stdout=logs[log], stderr=subprocess.STDOUT, env=env))

            common = ['--ros-args', '--params-file', str(sensors_config)]
            fake = ['-p', 'unity_capture_delay_sec:=0.002']       # the fake Unity has no JPEG-encode delay
            start([str(JOY_NODE)] + common + ['-p', f'socket_path:={sockets["joystick"]}'], 'joystick')
            start([str(SENSOR_NODES / 'sim_lidar')] + common + fake + ['-p', f'socket_path:={sockets["lidar"]}'], 'lidar')
            start([str(SENSOR_NODES / 'sim_oak')] + common + fake + ['-p', f'socket_path:={sockets["oak"]}'], 'oak')
            start([str(SENSOR_NODES / 'sim_vesc')] + common + ['-p', f'socket_path:={sockets["vesc"]}'], 'vesc')
            start([str(PROJECT / '.venv-autodrive-socketio/bin/python'), '-u', str(BRIDGE / 'receiver.py'),
                   '--port', str(port), '--joy-socket', str(sockets['joystick']), '--lidar-socket', str(sockets['lidar']),
                   '--oak-socket', str(sockets['oak']), '--vesc-socket', str(sockets['vesc']), '--command-timeout', '0.5'],
                  'bridge')
            launch = subprocess.Popen(['ros2', 'launch', str(BRIDGE / 'hybrid_confirmed_sim.launch.py')],
                                      stdout=logs['launch'], stderr=subprocess.STDOUT, env=env, start_new_session=True)
            # the 1112 BEV viewer on the simulated camera (same H as sim_oak's virtual OAK)
            start(['/usr/bin/python3', '-s', '-B', str(PROJECT / 'bev_3m_20261112' / 'ros_view.py'),
                   '--pixels-per-meter', str(BEV_PPM), '--headless', '--publish'], 'bev')
            if not wait_health(port, [sockets['lidar'], sockets['oak'], sockets['vesc']]):
                raise RuntimeError('receiver or sim nodes did not start; see ' + str(folder))
            monitor = Monitor()
            threading.Thread(target=rclpy.spin, args=(monitor,), daemon=True).start()
            time.sleep(4.0)

            wire = UnityWireClient(port)
            vp = VescParams()
            period = 1.0 / frame_hz
            v, max_speed, frames = 0.0, 0.0, 0
            lidar_idx, last_switch = 0, time.monotonic()
            started = next_frame = last = time.monotonic()
            while time.monotonic() - started < seconds:
                now = time.monotonic()
                if now < next_frame:
                    time.sleep(next_frame - now)
                next_frame += period
                if time.monotonic() - last_switch >= 1.0 / 40.0:
                    lidar_idx ^= 1
                    last_switch = time.monotonic()
                hold = time.monotonic() - started > 2.0
                payload = {
                    'V1 Throttle': '0', 'V1 Steering': '0', 'V1 Encoder Ticks': '0 0', 'V1 Encoder Angles': '0 0',
                    'V1 Position': '0 0 0', 'V1 Orientation Quaternion': '0 0 0 1', 'V1 Orientation Euler Angles': '0 0 0',
                    'V1 Linear Velocity': f'{v:.4f} 0.0000 0.0000', 'V1 Angular Velocity': '0.0000 0.0000 0.0000',
                    'V1 Linear Acceleration': '0.0000 0.0000 0.0000', 'V1 LIDAR Scan Rate': '40.0000',
                    'V1 LIDAR Angular Range': '-90 90 0.25', 'V1 LIDAR Linear Range': '0.06 50',
                    'V1 LIDAR Range Array': lidars[lidar_idx], 'V1 Front Camera Image': jpegs[frames % len(jpegs)],
                    'V1 Joystick Axes': '0 0.0000 0.0000', 'V1 Joystick Buttons': '0 0 0 0 0 0 0 0 ' + ('1 1' if hold else '0 0'),
                    'V1 Joystick Active': '1', 'V1 Joystick Source': 'keyboard',
                }
                wire.send_bridge(payload)
                frames += 1
                t_reply = time.monotonic()
                duty = monitor.latest_duty()
                target = max(0.0, duty) * vp.erpm_per_duty / vp.speed_to_erpm_gain
                v = max(0.0, v + (target - v) * (t_reply - last) / vp.motor_tau_sec)
                last = t_reply
                max_speed = max(max_speed, v)
            unity_fps = frames / (time.monotonic() - started)
        finally:
            if wire:
                wire.close()
            if launch is not None:
                launch.send_signal(signal.SIGINT)
                try:
                    launch.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGTERM)
            for p in procs:
                p.terminate()
            for p in procs:
                try:
                    p.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    p.kill()
            if monitor is not None:
                monitor.destroy_node()
            rclpy.try_shutdown()
            for handle in logs.values():
                handle.flush()
            launch_log = (folder / 'launch.log').read_text(errors='replace')
            oak_log = (folder / 'oak.log').read_text(errors='replace')

        lo = started + 3.0
        with monitor.lock:
            recv = {k: [t for t in v if t >= lo] for k, v in monitor.recv.items()}
            age = {k: list(v[len(v) // 5:]) for k, v in monitor.age.items()}
            duty, scan_len = list(monitor.duty), sorted(set(monitor.scan_len))
            last_state, counts, phases = dict(monitor.last), dict(monitor.counts), list(monitor.phases)
            bev, bev_count = monitor.bev, monitor.bev_count
        tapes = {x: tape_positions(bev, x) for x in (0.8, 1.2, 1.6, 2.0)} if bev is not None else {}
        failures = []
        print(f'\nfake Unity {unity_fps:.1f} fps, window {seconds - 3:g} s')
        print(f'{"topic":34s} {"car Hz":>7s} {"sim Hz":>7s} | {"car age ms":>10s} {"sim age ms":>10s}')
        for topic in list(Monitor.TOPICS) + ['/commands/servo/position', '/commands/motor/duty_cycle']:
            real = REAL.get(topic)
            hz, a = rate(recv[topic]), med(age[topic])
            print(f'{topic:34s} {str(real[0]) if real else "-":>7s} {str(hz):>7s} | '
                  f'{str(real[1]) if real else "-":>10s} {str(a):>10s}')
            tol = TOLERANCE.get(topic)
            if tol and real:
                if hz is None or abs(hz - real[0]) > tol[0]:
                    failures.append(f'{topic} rate {hz} vs {real[0]}')
                if a is None or abs(a - real[1]) > tol[1]:
                    failures.append(f'{topic} age {a} vs {real[1]} ms')
        variant = [line.split('VARIANT=', 1)[1] for line in launch_log.splitlines() if 'VARIANT=' in line]
        auto_duty = max([d for t, d in duty if t >= started + 2.5] or [0.0])
        auto_at = next((t for t, auto, _, _ in phases if auto), None)
        faults = [(round(t - started, 2), phase, fault) for t, _, phase, fault in phases
                  if auto_at is not None and t >= auto_at and (phase == 'FAULT' or fault)]
        last = last_state['/hybrid_drive/state'] if isinstance(last_state['/hybrid_drive/state'], dict) else {}
        summary = dict(unity_fps=round(unity_fps, 1), release_nodes_started=variant, scan_samples=scan_len,
                       auto_duty_max=round(auto_duty, 3), plant_max_speed_mps=round(max_speed, 3),
                       status_messages=counts,
                       phases=[(round(t - started, 2), auto, phase, fault) for t, auto, phase, fault in phases][:20],
                       last_state={k: last.get(k) for k in ('auto', 'phase', 'fault', 'v', 'delta')},
                       bev_frames=bev_count, bev_tape_y_m={str(x): y for x, y in tapes.items()},
                       sim_oak_status=[line for line in oak_log.splitlines() if 'fps ->' in line][-1:])
        print(json.dumps(summary, indent=1, default=str))
        if len(variant) != 3 or not all(f'expected_config={CONFIG_ID}' in line for line in variant):
            failures.append(f'release nodes did not all start with config {CONFIG_ID} ({len(variant)} of 3)')
        if 45.0 > (rate(recv['/commands/servo/position']) or 0):
            failures.append('safety_supervisor did not publish commands at 50 Hz')
        if auto_at is None:
            failures.append('the controller never reported AUTO (buttons 8+9 held)')
        if auto_duty <= 0.0 or max_speed < 0.3:
            failures.append(f'the car did not drive in AUTO (duty {auto_duty:.3f}, speed {max_speed:.2f} m/s)')
        if faults:
            failures.append(f'controller fault after AUTO: {faults[:3]}')
        if bev is None:
            failures.append('the 1112 BEV viewer published no image')
        else:
            for x, ys in tapes.items():          # the fake tape is at y = +-0.31 m: BEV must show it there
                if len(ys) != 2 or abs(ys[0] + 0.31) > 0.03 or abs(ys[1] - 0.31) > 0.03:
                    failures.append(f'BEV tape at x={x} m from the front axle: {ys} (expected -0.31, +0.31)')
        if failures:
            print('--- failures ---\n' + '\n'.join(failures))
            print('--- launch log (tail) ---\n' + '\n'.join(launch_log.splitlines()[-25:]))
        print('RESULT', 'PASS' if not failures else 'FAIL')
        return 0 if not failures else 1


if __name__ == '__main__':
    sys.exit(main())
