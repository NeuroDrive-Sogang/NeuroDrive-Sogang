"""VESC behaviour recorded on the vehicle, reproduced from Unity telemetry.

/sensors/core (vesc_msgs/VescStateStamped, empty frame_id, stamp = now):
  speed            electrical RPM; the stack converts with speed_to_erpm_gain=4614
                   (v [m/s] = ERPM / 4614), duty 0.09 settled near 5400 ERPM
  duty_cycle       the applied duty (equal to the last command, +-0.09 limit)
  displacement     tachometer: 6 counts per electrical revolution (signed)
  distance_traveled same, unsigned
  voltage_input    battery, 12.2 V during the recordings
  controller_id 19, fault_code 0, temperatures 0

Commands follow vesc_driver: commands/motor/duty_cycle, speed, brake and
commands/servo/position, clipped to the Jetson vesc_config.yaml limits
(duty +-0.09, servo 0..0.95). A duty command moves the speed like the recorded
car: dv/dt = (no-load speed of the duty - v) / motor_tau_sec (fitted on the
drive30s bags). Each Unity frame the speed the real car would have one frame
later is computed, and the throttle sent is the torque that holds the Unity car
at that speed against its losses (wheel damping, drag) plus the torque for the
change (mass x acceleration), so Unity follows the real car whatever
MotorTorque and Wheel Damping Rate the scene uses.
"""
from dataclasses import dataclass, field
import math

RECORDED_FRAME_ID = ''
RECORDED_CONTROLLER_ID = 19
TACHO_COUNTS_PER_EREV = 6.0


def clip(value, low, high):
    return max(low, min(high, value))


@dataclass
class VescLimits:
    duty_min: float = -0.09
    duty_max: float = 0.09
    servo_min: float = 0.0
    servo_max: float = 0.95
    speed_min: float = -23250.0
    speed_max: float = 23250.0


@dataclass
class VescParams:
    speed_to_erpm_gain: float = 4614.0     # ERPM per m/s (f1tenth_stack / controller)
    erpm_per_duty: float = 60000.0         # settled ERPM per unit duty (recorded 0.09 -> ~5400)
    battery_voltage: float = 12.2
    command_timeout_sec: float = 1.0       # VESC firmware timeout: no packet -> brake
    # Speed response of the recorded car (sensor_bags/drive30s_*): dv/dt = (duty no-load speed - v) / tau;
    # the two bags fit tau 0.21 s and 0.49 s.
    motor_tau_sec: float = 0.35
    # Unity car (Prefabs/F1TENTH and the F1TENTH_Simulation ver2 override) to turn the acceleration into
    # throttle: Unity total drive torque = throttle * MotorTorque, so throttle = m (a + drag v) r / MotorTorque.
    vehicle_mass_kg: float = 3.47          # Rigidbody mass
    unity_wheel_radius_m: float = 0.059    # WheelCollider radius
    unity_motor_torque_nm: float = 20.0    # VehicleController.MotorTorque in the scene (prefab 85.6)
    unity_linear_drag: float = 0.273       # Rigidbody drag
    # WheelCollider damping: torque = rate x wheel speed (rad/s) on every wheel. 0.25 is a full-size-car value;
    # on 5.9 cm wheels it is a strong brake (throttle 0.42 just to hold 0.5 m/s, and the Unity car settles to
    # the speed a throttle holds within about 12 ms). The real car has no such loss, so it is paid by the throttle.
    unity_wheel_damping_rate: float = 0.25
    unity_wheel_count: int = 4
    throttle_limit: float = 1.0
    # Servo calibration of hybrid_drive V14.7: output = center - steering * span,
    # span = center - servo_full_left for left turns, servo_full_right - center
    # for right turns; both end points measured at about 30 deg.
    servo_center: float = 0.455
    servo_full_left: float = 0.0           # servo value at normalized steering +1 (left)
    servo_full_right: float = 0.94         # servo value at normalized steering -1 (right)
    max_steer_deg: float = 30.0            # wheel angle at full deflection
    unity_steering_limit_deg: float = 30.0  # VehicleController.SteeringLimit
    current_per_mps_error: float = 30.0    # synthetic motor current model (A per m/s)
    current_limit: float = 60.0
    tacho_counts_per_erev: float = TACHO_COUNTS_PER_EREV
    limits: VescLimits = field(default_factory=VescLimits)


class VescSim:
    """Command input, Unity actuation output and VescState telemetry."""

    def __init__(self, params=None, initial_displacement=0, initial_distance=0):
        self.p = params or VescParams()
        self.mode = None               # 'duty' | 'speed' | 'brake'
        self.command = 0.0
        self.command_time = None
        self.servo = None              # None until the first servo command
        self.speed_mps = 0.0
        self.erpm = 0.0
        self.displacement = float(initial_displacement)
        self.distance = float(initial_distance)
        self.charge_drawn = 0.0
        self.charge_regen = 0.0
        self.energy_drawn = 0.0
        self.energy_regen = 0.0
        self.frame_dt = 0.1             # Unity frame interval (filtered): how long a throttle is held
        self.applied_duty = 0.0
        self.current_motor = 0.0
        self.throttle = 0.0
        self.steering = 0.0
        self.last_update = None
        self.timed_out = False

    # ---- command side (ROS subscriptions) ----
    def set_duty(self, duty, now):
        if not math.isfinite(duty):
            raise ValueError('duty must be finite')
        self.mode, self.command, self.command_time = 'duty', clip(duty, self.p.limits.duty_min, self.p.limits.duty_max), now
        return self.command

    def set_speed(self, erpm, now):
        if not math.isfinite(erpm):
            raise ValueError('speed must be finite')
        self.mode, self.command, self.command_time = 'speed', clip(erpm, self.p.limits.speed_min, self.p.limits.speed_max), now
        return self.command

    def set_brake(self, now):
        self.mode, self.command, self.command_time = 'brake', 0.0, now

    def set_servo(self, servo, now):
        if not math.isfinite(servo):
            raise ValueError('servo must be finite')
        self.servo = clip(servo, self.p.limits.servo_min, self.p.limits.servo_max)
        return self.servo

    # ---- derived targets ----
    def target_speed(self, now):
        if self.mode is None or self.command_time is None:
            return 0.0
        if now - self.command_time > self.p.command_timeout_sec:
            return 0.0
        if self.mode == 'duty':
            return self.command * self.p.erpm_per_duty / self.p.speed_to_erpm_gain
        if self.mode == 'speed':
            return self.command / self.p.speed_to_erpm_gain
        return 0.0

    def duty_for_report(self, now):
        if self.mode is None or self.command_time is None or now - self.command_time > self.p.command_timeout_sec:
            return 0.0
        if self.mode == 'duty':
            return self.command
        if self.mode == 'speed':
            return clip(self.command / self.p.erpm_per_duty, self.p.limits.duty_min, self.p.limits.duty_max)
        return 0.0

    def unity_steering(self):
        if self.servo is None:
            return 0.0
        offset = self.p.servo_center - self.servo
        span = (self.p.servo_center - self.p.servo_full_left if offset >= 0.0
                else self.p.servo_full_right - self.p.servo_center)
        norm = clip(offset / span, -1.0, 1.0)
        angle_deg = norm * self.p.max_steer_deg
        return clip(angle_deg / self.p.unity_steering_limit_deg, -1.0, 1.0)

    # ---- plant side (Unity telemetry) ----
    def update(self, speed_mps, now):
        """Consume a measured body speed; return (unity_throttle, unity_steering)."""
        if not math.isfinite(speed_mps):
            raise ValueError('speed must be finite')
        dt = 0.0 if self.last_update is None else clip(now - self.last_update, 0.0, 0.5)
        self.last_update = now
        self.speed_mps = speed_mps
        self.erpm = speed_mps * self.p.speed_to_erpm_gain
        self.timed_out = (self.mode is not None and self.command_time is not None
                          and now - self.command_time > self.p.command_timeout_sec)

        target = self.target_speed(now)
        error = target - speed_mps
        if dt > 0.0:
            self.frame_dt += 0.3 * (dt - self.frame_dt)
        # duty 0 / no command / timeout / brake: throttle 0, Unity's zero-throttle brake stops the car at once
        # (the real car stops immediately when the dead-man buttons are released, i.e. at duty 0)
        throttle = 0.0
        p = self.p
        if self.mode in ('duty', 'speed') and not self.timed_out and target != 0.0:
            # speed of the real car one Unity frame later (Unity keeps this throttle until the next frame)
            hold = clip(self.frame_dt, 0.02, 0.5)
            # (duty below the speed: the same response downwards; negative throttle = Unity reverse torque)
            u = target + (speed_mps - target) * math.exp(-hold / p.motor_tau_sec)
            accel = (u - speed_mps) / hold
            damping = p.unity_wheel_count * p.unity_wheel_damping_rate * u / p.unity_wheel_radius_m
            force = p.vehicle_mass_kg * (accel + p.unity_linear_drag * u)
            throttle = clip((damping + force * p.unity_wheel_radius_m) / p.unity_motor_torque_nm,
                            -p.throttle_limit, p.throttle_limit)
        self.throttle = throttle
        self.steering = self.unity_steering()

        self.applied_duty = self.duty_for_report(now)
        self.current_motor = clip(self.p.current_per_mps_error * error if target != 0.0 or abs(speed_mps) > 0.02 else 0.0,
                                  -self.p.current_limit, self.p.current_limit)
        erev_per_sec = self.erpm / 60.0
        self.displacement += erev_per_sec * self.p.tacho_counts_per_erev * dt
        self.distance += abs(erev_per_sec) * self.p.tacho_counts_per_erev * dt
        current_input = self.current_motor * self.applied_duty
        hours = dt / 3600.0
        if current_input >= 0.0:
            self.charge_drawn += current_input * hours
            self.energy_drawn += current_input * self.p.battery_voltage * hours
        else:
            self.charge_regen += -current_input * hours
            self.energy_regen += -current_input * self.p.battery_voltage * hours
        return throttle, self.steering

    def state_fields(self):
        """Values for vesc_msgs/VescState in message field order."""
        duty = self.applied_duty
        return {
            'temp_fet': 0.0, 'temp_motor': 0.0,
            'current_motor': self.current_motor,
            'current_input': self.current_motor * duty,
            'avg_id': 0.0, 'avg_iq': self.current_motor,
            'duty_cycle': duty, 'speed': float(round(self.erpm)),
            'voltage_input': self.p.battery_voltage,
            'charge_drawn': self.charge_drawn, 'charge_regen': self.charge_regen,
            'energy_drawn': self.energy_drawn, 'energy_regen': self.energy_regen,
            'displacement': int(self.displacement), 'distance_traveled': int(self.distance),
            'fault_code': 0,
            'pid_pos_now': (self.displacement / self.p.tacho_counts_per_erev * 360.0) % 360.0,
            'controller_id': RECORDED_CONTROLLER_ID,
            'ntc_temp_mos1': 0.0, 'ntc_temp_mos2': 0.0, 'ntc_temp_mos3': 0.0,
            'avg_vd': 0.0, 'avg_vq': duty * self.p.battery_voltage / math.sqrt(3.0),
        }
