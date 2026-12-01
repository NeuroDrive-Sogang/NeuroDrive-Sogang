"""Independent ROS 2 node publishing the recorded /scan layout from Unity LiDAR telemetry."""
from array import array
import math
from pathlib import Path
import signal
import time

import numpy as np
import rclpy
import rclpy.time
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from .common import DelayLine, RateLimitedLog, packet_for_vehicle, recorded_qos, ros_time_ns
from .ipc import FrameServer
from .lidar_model import (RECORDED_ANGLE_MAX, RECORDED_ANGLE_MIN, RECORDED_FRAME_ID,
                          RECORDED_RANGE_MAX, RECORDED_RANGE_MIN, RECORDED_SAMPLES,
                          ScanResampler, UnityLayout, decode_array)


def float_array(values):
    out = array('f')
    out.frombytes(np.ascontiguousarray(values, dtype='<f4').tobytes())
    return out


class SimLidar(Node):
    def __init__(self):
        super().__init__('sim_lidar')
        self.declare_parameter('socket_path', str(Path.home() / '.cache/f1tenth-sim/lidar.sock'))
        self.declare_parameter('vehicle_id', 1)
        self.declare_parameter('topic_name', 'scan')
        self.declare_parameter('frame_id', RECORDED_FRAME_ID)
        self.declare_parameter('samples', RECORDED_SAMPLES)
        self.declare_parameter('angle_min', RECORDED_ANGLE_MIN)
        self.declare_parameter('angle_max', RECORDED_ANGLE_MAX)
        self.declare_parameter('range_min', RECORDED_RANGE_MIN)
        self.declare_parameter('range_max', RECORDED_RANGE_MAX)
        # Raw scan angle 0 is the vehicle rear on this car (controller scan_yaw_deg=180)
        # and the mount hides +-45.5 deg around it (measured from the recordings).
        self.declare_parameter('scan_yaw_deg', 180.0)
        self.declare_parameter('blind_sector_center_deg', 0.0)
        self.declare_parameter('blind_sector_half_deg', 45.5)
        # Unity LIDAR component settings of the F1TENTH scene; overridden by the
        # "LIDAR Angular Range" telemetry field when Socket.cs sends it.
        self.declare_parameter('unity_min_angle_deg', -90.0)
        self.declare_parameter('unity_max_angle_deg', 90.0)
        self.declare_parameter('unity_resolution_deg', 0.25)
        self.declare_parameter('default_scan_rate_hz', 30.0)
        self.declare_parameter('default_intensity', 47.0)
        self.declare_parameter('poll_rate_hz', 200.0)
        self.declare_parameter('input_timeout_sec', 1.0)
        # Real-car timing (sensor_bags/drive30s_*: /scan arrives 33.6 ms after its header
        # stamp, the start of the sweep). The scan is stamped with the Unity capture time
        # (receiver arrival - unity_capture_delay_sec) and published latency_sec later.
        self.declare_parameter('latency_sec', 0.0336)
        # The real SLLIDAR sweeps on its own 30 Hz clock (bag: 33.7 ms median interval).
        # Each tick takes the newest Unity scan, so the rate does not depend on the Unity
        # frame rate (Unity frames at 60 fps would otherwise give 33-34 Hz).
        self.declare_parameter('publish_rate_hz', 30.0)
        self.declare_parameter('unity_capture_delay_sec', 0.015)

        gp = lambda name: self.get_parameter(name).value  # noqa: E731
        self.vehicle_id = int(gp('vehicle_id'))
        self.frame_id = str(gp('frame_id'))
        self.samples = int(gp('samples'))
        self.angle_min = float(gp('angle_min'))
        self.angle_max = float(gp('angle_max'))
        self.range_min = float(gp('range_min'))
        self.range_max = float(gp('range_max'))
        self.scan_yaw_deg = float(gp('scan_yaw_deg'))
        self.blind_center = float(gp('blind_sector_center_deg'))
        self.blind_half = float(gp('blind_sector_half_deg'))
        self.default_rate = float(gp('default_scan_rate_hz'))
        self.default_intensity = float(gp('default_intensity'))
        self.input_timeout = float(gp('input_timeout_sec'))
        self.latency = float(gp('latency_sec'))
        self.publish_rate = float(gp('publish_rate_hz'))
        self.capture_delay = float(gp('unity_capture_delay_sec'))
        poll_rate = float(gp('poll_rate_hz'))
        if not (0.0 <= self.latency < 1.0 and 0.0 <= self.capture_delay < 1.0 and self.publish_rate > 0):
            raise ValueError('latency_sec and unity_capture_delay_sec must be in [0, 1) s')
        if self.vehicle_id < 1 or self.samples < 2 or not 0 < self.range_min < self.range_max:
            raise ValueError('invalid vehicle_id, samples or range limits')
        if not (self.angle_max > self.angle_min and poll_rate > 0 and self.default_rate > 0
                and self.input_timeout > 0 and 0 <= self.blind_half <= 180):
            raise ValueError('invalid angle, rate, timeout or blind sector parameters')
        self.param_layout = UnityLayout(float(gp('unity_min_angle_deg')),
                                        float(gp('unity_max_angle_deg')),
                                        float(gp('unity_resolution_deg')))

        self.server = FrameServer(Path(str(gp('socket_path'))).expanduser())
        self.publisher = self.create_publisher(LaserScan, str(gp('topic_name')), recorded_qos())
        self.timer = self.create_timer(1.0 / poll_rate, self._tick)
        self.log = RateLimitedLog(self.get_logger())
        self.delay = DelayLine('sim_lidar-delay')
        self._last_stamp_ns = 0
        self._pending = None                         # newest Unity scan not yet published
        self.scan_timer = self.create_timer(1.0 / self.publish_rate, self._scan_clock)
        self._rate_warned = False
        self._resampler = None
        self._resampler_key = None
        self._last_encoded = None
        self._last_publish = None
        self._last_input = None
        self._status = None
        self.get_logger().info(
            f'Publishing {self.publisher.topic_name}: LaserScan frame={self.frame_id}, '
            f'{self.samples} samples, angle [{self.angle_min:.4f}, {self.angle_max:.4f}] rad, '
            f'range [{self.range_min}, {self.range_max}] m, scan_yaw={self.scan_yaw_deg:g} deg, '
            f'blind +-{self.blind_half:g} deg, {self.publish_rate:g} Hz clock, stamp = Unity capture, '
            f'published {1000 * self.latency:.1f} ms later; '
            f'input={self.server.path}')

    def _tick(self):
        if not rclpy.ok():
            return
        try:
            frames = self.server.poll()
        except OSError as error:
            self.log.warn('poll', f'LiDAR IPC error: {error}')
            frames = []
        latest = None
        for frame in frames:
            try:
                packet = packet_for_vehicle(frame, self.vehicle_id)
            except (ValueError, KeyError, TypeError) as error:
                self.log.warn('packet', f'Invalid LiDAR packet ignored: {error}')
                continue
            if packet is not None and packet.get('type', 'lidar') == 'lidar':
                latest = packet
        now = time.monotonic()
        if latest is not None:
            self._last_input = now
            self._pending = latest
        status = ('waiting' if self._last_input is None else
                  'stale' if now - self._last_input > self.input_timeout else 'active')
        if status != self._status:
            self.get_logger().info(f'LiDAR telemetry: {status}'
                                   + ('; no scans published' if status != 'active' else ''))
            self._status = status

    def _scan_clock(self):
        packet, self._pending = self._pending, None
        if packet is None:
            return                                   # no new Unity frame since the last sweep
        try:
            self._handle(packet, time.monotonic())
        except (ValueError, KeyError, TypeError, OSError, EOFError) as error:
            self.log.warn('scan', f'Unity LiDAR scan rejected: {error}')

    def _handle(self, packet, now):
        try:
            scan_rate = float(packet.get('scan_rate_hz') or 0.0)
        except (TypeError, ValueError):
            scan_rate = 0.0
        if not math.isfinite(scan_rate) or scan_rate <= 0:
            scan_rate = self.default_rate
        if scan_rate < 0.95 * self.publish_rate and not self._rate_warned:
            self.get_logger().warning(f'Unity LIDAR ScanRate {scan_rate:g} Hz < {self.publish_rate:g} Hz of the real '
                                      'sensor: consecutive scans will repeat; set ScanRate 30 in the scene')
            self._rate_warned = True
        # A real LiDAR streams at its rate even when nothing in view moves, so an
        # unchanged Unity array (static scene) is published again with a new stamp.
        encoded = packet.get('ranges')
        ranges = decode_array(encoded)
        layout = (UnityLayout.parse(packet['angular_range'])
                  if packet.get('angular_range') else self.param_layout)
        key = (layout, len(ranges))
        if key != self._resampler_key:
            self._resampler = ScanResampler(layout, len(ranges), self.scan_yaw_deg,
                                            self.blind_center, self.blind_half, self.samples,
                                            self.angle_min, self.angle_max)
            self._resampler_key = key
            source = 'telemetry' if packet.get('angular_range') else 'parameters'
            self.get_logger().info(
                f'Unity LiDAR layout ({source}): {len(ranges)} samples, '
                f'{layout.min_angle_deg:g}..{layout.max_angle_deg:g} deg step {layout.resolution_deg:g}; '
                f'covers {100 * self._resampler.covered_fraction:.0f}% of the recorded grid, '
                f'blind {100 * self._resampler.blind_fraction:.0f}%')
            if len(ranges) != layout.nominal_samples:
                self.get_logger().warning(
                    f'Unity sent {len(ranges)} samples but the layout implies {layout.nominal_samples}; '
                    'check unity_*_deg parameters or the LIDAR component settings')
        intensities = decode_array(packet['intensities']) if packet.get('intensities') else None
        out_ranges, out_intensities = self._resampler.resample(
            ranges, intensities, self.range_min, self.range_max, self.default_intensity)

        message = LaserScan()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        message.angle_min = self.angle_min
        message.angle_max = self.angle_max
        message.angle_increment = self._resampler.angle_increment
        message.scan_time = 1.0 / self.publish_rate
        message.time_increment = message.scan_time / (self.samples - 1)
        message.range_min = self.range_min
        message.range_max = self.range_max
        message.ranges = float_array(out_ranges)
        message.intensities = float_array(out_intensities)
        capture = float(packet.get('received_monotonic', now)) - self.capture_delay
        stamp_ns = max(ros_time_ns(self.get_clock(), capture), self._last_stamp_ns + 1000)
        self._last_stamp_ns = stamp_ns
        message.header.stamp = rclpy.time.Time(nanoseconds=stamp_ns).to_msg()
        self.delay.at(capture + self.latency, lambda m=message: self.publisher.publish(m))

    def destroy_node(self):
        self.delay.close()
        self.server.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SimLidar()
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
