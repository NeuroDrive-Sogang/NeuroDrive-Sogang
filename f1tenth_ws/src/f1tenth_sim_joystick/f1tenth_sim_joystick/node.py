"""Independent ROS 2 node receiving local keyboard telemetry and publishing /joy."""
import errno
import json
import math
import os
from pathlib import Path
import signal
import socket
import stat
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Joy

from .input_state import effective_input, load_intervals, parse_packet


class SimJoystick(Node):
    def __init__(self):
        super().__init__('sim_joystick')
        self.declare_parameter('socket_path', str(Path.home() / '.cache/f1tenth-sim/joystick.sock'))
        self.declare_parameter('vehicle_id', 1)
        self.declare_parameter('publish_rate_hz', 20.0)
        # Recorded /joy intervals of the real joy_node (sim_bridge/bag_timing.py JSON); '' = fixed rate
        self.declare_parameter('publish_interval_file', '')
        self.declare_parameter('publish_interval_topic', '/joy')
        self.declare_parameter('input_timeout_sec', 0.15)
        self.declare_parameter('topic_name', '/joy')
        self.declare_parameter('frame_id', 'joy')
        self.socket_path = Path(self.get_parameter('socket_path').value).expanduser()
        self.vehicle_id = int(self.get_parameter('vehicle_id').value)
        self.timeout = float(self.get_parameter('input_timeout_sec').value)
        rate = float(self.get_parameter('publish_rate_hz').value)
        self.frame_id = self.get_parameter('frame_id').value
        if not (math.isfinite(rate) and rate > 0 and math.isfinite(self.timeout) and self.timeout > 0):
            raise ValueError('rate and timeout must be positive and finite')
        if self.vehicle_id < 1 or not self.socket_path.is_absolute() or len(os.fsencode(self.socket_path)) > 107:
            raise ValueError('invalid vehicle ID or Unix socket path')
        self._socket = None
        self._socket_inode = None
        self._latest = None
        self._last_status = None
        self._last_warning = 0.0
        self._bind_socket()
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                         reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE)
        self.publisher = self.create_publisher(Joy, self.get_parameter('topic_name').value, qos)
        self.timer = self.create_timer(1.0 / rate, self._tick)
        self._intervals, self._interval_index = None, 0
        timing = f'{rate:g} Hz'
        interval_file = str(self.get_parameter('publish_interval_file').value).strip()
        if interval_file:
            self._intervals = load_intervals(interval_file, str(self.get_parameter('publish_interval_topic').value))
            self._schedule_next()
            ordered = sorted(self._intervals)
            timing = (f'{len(ordered)} recorded intervals ({interval_file}): {len(ordered) / sum(ordered):.1f} Hz mean, '
                      f'median {ordered[len(ordered) // 2] * 1000:.1f} ms, max {ordered[-1] * 1000:.0f} ms')
        self.get_logger().info(f'Publishing {self.publisher.topic_name}: Joy, 8 axes, 24 buttons, '
                               f'frame={self.frame_id}, {timing}; input={self.socket_path}')

    def _schedule_next(self):
        """Next publish after the next recorded interval (the timer is re-armed every tick)."""
        value = self._intervals[self._interval_index]
        self._interval_index = (self._interval_index + 1) % len(self._intervals)
        self.timer.timer_period_ns = max(1, int(value * 1e9))
        self.timer.reset()

    def _bind_socket(self):
        self.socket_path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        if self.socket_path.exists() or self.socket_path.is_symlink():
            existing = self.socket_path.lstat()
            if not stat.S_ISSOCK(existing.st_mode) or existing.st_uid != os.getuid():
                raise RuntimeError(f'refusing to replace a non-owned socket: {self.socket_path}')
            with socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM) as probe:
                try:
                    probe.connect(str(self.socket_path))
                except OSError as error:
                    if error.errno not in (errno.ECONNREFUSED, errno.ENOENT):
                        raise
                else:
                    raise RuntimeError(f'another joystick adapter is using {self.socket_path}')
            self.socket_path.unlink(missing_ok=True)
        self._socket = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
        try:
            self._socket.bind(str(self.socket_path))
            os.chmod(self.socket_path, 0o600)
            self._socket_inode = self.socket_path.stat().st_ino
            self._socket.setblocking(False)
        except Exception:
            self._socket.close()
            raise

    def _tick(self):
        if self._intervals is not None:
            self._schedule_next()
        # Drain queued packets so control sees the newest input, not a backlog.
        for _ in range(100):
            try:
                raw = self._socket.recv(8193)
            except BlockingIOError:
                break
            try:
                if len(raw) > 8192:
                    raise ValueError('oversized packet')
                state = parse_packet(json.loads(raw), self.vehicle_id)
                if state is not None and (self._latest is None or
                        state.received_monotonic >= self._latest.received_monotonic):
                    self._latest = state
            except (ValueError, KeyError, TypeError, UnicodeError) as error:
                self._latest = None
                now = time.monotonic()
                if now - self._last_warning > 5:
                    self.get_logger().warning(f'Invalid joystick packet; neutral input used: {error}')
                    self._last_warning = now
        axes, buttons, status = effective_input(self._latest, time.monotonic(), self.timeout)
        message = Joy()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        message.axes = list(axes)
        message.buttons = list(buttons)
        self.publisher.publish(message)
        if status != self._last_status:
            self.get_logger().info(f'Keyboard input: {status}' +
                                   ('; neutral axes/buttons published' if status != 'active' else ''))
            self._last_status = status

    def destroy_node(self):
        if self._socket is not None:
            self._socket.close()
            self._socket = None
        try:
            if self.socket_path.exists() and self.socket_path.lstat().st_ino == self._socket_inode:
                self.socket_path.unlink()
        except OSError:
            pass
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SimJoystick()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # ros2 launch / a terminal Ctrl+C can deliver a second SIGINT while the
        # node is being destroyed; finish the cleanup instead of aborting it.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
