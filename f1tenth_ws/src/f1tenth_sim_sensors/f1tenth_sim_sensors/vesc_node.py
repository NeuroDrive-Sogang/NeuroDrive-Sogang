"""Independent ROS 2 node reproducing vesc_driver_node against the Unity vehicle.

Subscribes to the same command topics as the real driver and publishes
sensors/core with the recorded VescStateStamped layout. Drive commands are
converted to Unity throttle/steering and returned to the Socket.IO receiver
over the same local connection that delivers vehicle telemetry.
"""
import math
from pathlib import Path
import signal
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped

from .common import IntervalReplay, RateLimitedLog, packet_for_vehicle, parse_vector, recorded_qos
from .ipc import FrameServer
from .vesc_model import RECORDED_FRAME_ID, VescLimits, VescParams, VescSim


class SimVesc(Node):
    def __init__(self):
        super().__init__('sim_vesc')
        self.declare_parameter('socket_path', str(Path.home() / '.cache/f1tenth-sim/vesc.sock'))
        self.declare_parameter('vehicle_id', 1)
        self.declare_parameter('state_rate_hz', 10.0)
        # Recorded publish intervals of the real vesc_driver (sim_bridge/bag_timing.py JSON);
        # '' publishes at the fixed state_rate_hz instead.
        self.declare_parameter('state_interval_file', '')
        self.declare_parameter('state_interval_topic', '/sensors/core')
        self.declare_parameter('poll_rate_hz', 100.0)
        self.declare_parameter('input_timeout_sec', 1.0)
        self.declare_parameter('frame_id', RECORDED_FRAME_ID)
        defaults = VescParams()
        model_params = ('speed_to_erpm_gain', 'erpm_per_duty', 'battery_voltage', 'command_timeout_sec',
                        'motor_tau_sec', 'vehicle_mass_kg', 'unity_wheel_radius_m',
                        'unity_motor_torque_nm', 'unity_linear_drag', 'unity_wheel_damping_rate', 'throttle_limit',
                        'servo_center',
                        'servo_full_left', 'servo_full_right', 'max_steer_deg',
                        'unity_steering_limit_deg', 'current_per_mps_error', 'current_limit',
                        'tacho_counts_per_erev')
        for name in model_params:
            self.declare_parameter(name, float(getattr(defaults, name)))
        limits = VescLimits()
        for name in ('duty_cycle_min', 'duty_cycle_max', 'servo_min', 'servo_max', 'speed_min', 'speed_max'):
            self.declare_parameter(name, float(getattr(limits, name.replace('duty_cycle', 'duty'))))
        self.declare_parameter('initial_displacement', 0)
        self.declare_parameter('initial_distance_traveled', 0)

        gp = lambda name: self.get_parameter(name).value  # noqa: E731
        self.vehicle_id = int(gp('vehicle_id'))
        self.frame_id = str(gp('frame_id'))
        self.input_timeout = float(gp('input_timeout_sec'))
        state_rate, poll_rate = float(gp('state_rate_hz')), float(gp('poll_rate_hz'))
        params = VescParams(
            **{name: float(gp(name)) for name in model_params},
            limits=VescLimits(float(gp('duty_cycle_min')), float(gp('duty_cycle_max')),
                              float(gp('servo_min')), float(gp('servo_max')),
                              float(gp('speed_min')), float(gp('speed_max'))))
        if self.vehicle_id < 1 or state_rate <= 0 or poll_rate <= 0 or self.input_timeout <= 0:
            raise ValueError('invalid vehicle_id or rate parameters')
        if (params.speed_to_erpm_gain <= 0 or params.erpm_per_duty <= 0
                or not params.servo_full_left < params.servo_center < params.servo_full_right
                or params.unity_steering_limit_deg <= 0 or params.command_timeout_sec <= 0
                or params.limits.duty_min > params.limits.duty_max
                or params.limits.servo_min > params.limits.servo_max
                or params.limits.speed_min > params.limits.speed_max):
            raise ValueError('invalid VESC model parameters')
        self.sim = VescSim(params, int(gp('initial_displacement')), int(gp('initial_distance_traveled')))

        self.server = FrameServer(Path(str(gp('socket_path'))).expanduser())
        qos = recorded_qos()
        self.state_pub = self.create_publisher(VescStateStamped, 'sensors/core', qos)
        self.servo_echo_pub = self.create_publisher(Float64, 'sensors/servo_position_command', qos)
        self.create_subscription(Float64, 'commands/motor/duty_cycle', self._duty_cb, 10)
        self.create_subscription(Float64, 'commands/motor/speed', self._speed_cb, 10)
        self.create_subscription(Float64, 'commands/motor/brake', self._brake_cb, 10)
        self.create_subscription(Float64, 'commands/motor/current', self._unsupported_cb('current'), 10)
        self.create_subscription(Float64, 'commands/motor/position', self._unsupported_cb('position'), 10)
        self.create_subscription(Float64, 'commands/servo/position', self._servo_cb, 10)
        self.poll_timer = self.create_timer(1.0 / poll_rate, self._tick)
        self.state_timer = self.create_timer(1.0 / state_rate, self._publish_state)
        self.replay = None
        if str(gp('state_interval_file')).strip():
            self.replay = IntervalReplay.load(str(gp('state_interval_file')), str(gp('state_interval_topic')))
            self._schedule_next_state()
        self.log = RateLimitedLog(self.get_logger())
        self._last_input = None
        self._status = None
        self._timeout_logged = False
        timing = self.replay.summary() if self.replay else f'{state_rate:g} Hz'
        self.get_logger().info(
            f'Publishing {self.state_pub.topic_name}: VescStateStamped at {timing}, '
            f'{params.speed_to_erpm_gain:g} ERPM per m/s, duty {params.limits.duty_min:g}..{params.limits.duty_max:g}, '
            f'servo {params.limits.servo_min:g}..{params.limits.servo_max:g}, '
            f'{params.battery_voltage:g} V; input={self.server.path}')

    # ---- command subscriptions (same topics as vesc_driver_node) ----
    def _duty_cb(self, msg):
        try:
            applied = self.sim.set_duty(float(msg.data), time.monotonic())
        except ValueError as error:
            self.log.warn('duty', f'duty_cycle rejected: {error}')
            return
        if applied != msg.data:
            self.log.warn('duty_clip', f'duty_cycle {msg.data:.4f} clipped to {applied:.4f}')

    def _speed_cb(self, msg):
        try:
            applied = self.sim.set_speed(float(msg.data), time.monotonic())
        except ValueError as error:
            self.log.warn('speed', f'speed rejected: {error}')
            return
        if applied != msg.data:
            self.log.warn('speed_clip', f'speed {msg.data:.0f} ERPM clipped to {applied:.0f}')

    def _brake_cb(self, msg):
        self.sim.set_brake(time.monotonic())

    def _unsupported_cb(self, name):
        def callback(msg):
            self.log.warn('unsupported_' + name, f'commands/motor/{name} is not simulated; ignored')
        return callback

    def _servo_cb(self, msg):
        try:
            applied = self.sim.set_servo(float(msg.data), time.monotonic())
        except ValueError as error:
            self.log.warn('servo', f'servo position rejected: {error}')
            return
        echo = Float64()
        echo.data = float(applied)
        self.servo_echo_pub.publish(echo)

    # ---- plant side ----
    def _tick(self):
        if not rclpy.ok():
            return
        try:
            frames = self.server.poll()
        except OSError as error:
            self.log.warn('poll', f'VESC IPC error: {error}')
            frames = []
        now = time.monotonic()
        for frame in frames:
            try:
                packet = packet_for_vehicle(frame, self.vehicle_id)
                if packet is None or packet.get('type', 'vesc') != 'vesc':
                    continue
                speed = parse_vector(packet['linear_velocity'], 3)[0]
                throttle, steering = self.sim.update(speed, now)
            except (ValueError, KeyError, TypeError) as error:
                self.log.warn('packet', f'Invalid vehicle state packet ignored: {error}')
                continue
            self._last_input = now
            self.server.send({'type': 'command', 'vehicle_id': self.vehicle_id,
                              'throttle': round(throttle, 5), 'steering': round(steering, 5),
                              'sent_monotonic': now})
        if self.sim.timed_out and not self._timeout_logged:
            self.get_logger().warning(
                f'No motor command for {self.sim.p.command_timeout_sec:g} s; motor released (duty 0)')
            self._timeout_logged = True
        elif not self.sim.timed_out:
            self._timeout_logged = False
        status = ('waiting' if self._last_input is None else
                  'stale' if now - self._last_input > self.input_timeout else 'active')
        if status != self._status:
            self.get_logger().info(f'Vehicle telemetry: {status}'
                                   + ('; sensors/core not published' if status != 'active' else ''))
            self._status = status

    def _schedule_next_state(self):
        """Next sensors/core publish after the next recorded interval (one-shot style timer)."""
        self.state_timer.timer_period_ns = max(1, int(self.replay.next() * 1e9))
        self.state_timer.reset()

    def _publish_state(self):
        now = time.monotonic()
        if self.replay is not None:
            self._schedule_next_state()
        if not rclpy.ok() or self._last_input is None or now - self._last_input > self.input_timeout:
            return  # a disconnected VESC publishes nothing
        message = VescStateStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self.frame_id
        for name, value in self.sim.state_fields().items():
            setattr(message.state, name, value)
        self.state_pub.publish(message)

    def destroy_node(self):
        self.server.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SimVesc()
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
