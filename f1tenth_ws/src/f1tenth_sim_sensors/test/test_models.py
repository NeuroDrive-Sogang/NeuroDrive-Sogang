"""Unit tests for the recorded-layout conversions (no ROS runtime needed)."""
import base64
import gzip
import json
import math
import os
from pathlib import Path
import socket
import struct
import tempfile
import unittest

import numpy as np

from f1tenth_sim_sensors import ipc
from f1tenth_sim_sensors.camera_model import PinholeCamera, reprojection_maps
from f1tenth_sim_sensors.common import DelayLine, IntervalReplay
from f1tenth_sim_sensors import lane_unet
from f1tenth_sim_sensors.lidar_model import (RECORDED_SAMPLES, ScanResampler, UnityLayout,
                                             decode_array)
from f1tenth_sim_sensors.oak_model import (CAMERA_INFO, STATIC_TRANSFORMS, body_to_imu,
                                           fit_resolution, imu_sample, jpeg_dimensions)
from f1tenth_sim_sensors.vesc_model import VescParams, VescSim


def unity_array(values):
    return base64.b64encode(gzip.compress("\n".join(values).encode())).decode()


def raw_index(angle_deg, samples=RECORDED_SAMPLES):
    """Index of a raw scan angle in the recorded -pi..pi grid."""
    return int(round((angle_deg + 180.0) / (360.0 / (samples - 1))))


class LidarTest(unittest.TestCase):
    def test_decode_unity_array_handles_inf(self):
        values = decode_array(unity_array(["1.5", "2.25", "inf", "Infinity", "0.1"]))
        self.assertEqual(values.dtype, np.float32)
        self.assertEqual(list(values[:2]), [1.5, 2.25])
        self.assertTrue(math.isinf(values[2]) and math.isinf(values[3]))
        with self.assertRaises(ValueError):
            decode_array(unity_array(["nan"]))
        with self.assertRaises(ValueError):
            decode_array("")

    def test_scene_layout_front_half(self):
        layout = UnityLayout.parse("-90 90 0.25")
        self.assertEqual(layout.nominal_samples, 721)
        self.assertEqual(layout.step_deg, 0.25)
        resampler = ScanResampler(layout, 721)
        unity = np.arange(721, dtype=np.float32) * 0.01 + 1.0   # sample j -> 1 + 0.01 j
        ranges, intensities = resampler.resample(unity)
        self.assertEqual(len(ranges), RECORDED_SAMPLES)
        self.assertAlmostEqual(resampler.angle_increment, 2 * math.pi / 2159)
        # raw +-180 deg = vehicle front = Unity sample 360
        self.assertAlmostEqual(ranges[0], 1.0 + 3.60, places=5)
        self.assertAlmostEqual(ranges[-1], 1.0 + 3.60, places=5)
        # raw -90 deg = vehicle left (+90) = Unity sample 720; raw +90 = right = sample 0
        self.assertAlmostEqual(ranges[raw_index(-90)], 1.0 + 7.20, places=5)
        self.assertAlmostEqual(ranges[raw_index(90)], 1.0, places=5)
        # raw 0 deg = vehicle rear: blind on the real car
        self.assertTrue(math.isinf(ranges[raw_index(0)]))
        self.assertTrue(math.isinf(ranges[raw_index(45)]))
        # raw +-(45.5..90) deg = vehicle angles beyond +-90: not covered by this layout
        self.assertTrue(math.isinf(ranges[raw_index(60)]))
        self.assertTrue(math.isinf(ranges[raw_index(-60)]))
        self.assertEqual(intensities[0], 47.0)
        self.assertEqual(intensities[raw_index(0)], 0.0)
        self.assertAlmostEqual(resampler.blind_fraction, 91.0 / 360.0, places=2)

    def test_range_limits_and_intensities(self):
        resampler = ScanResampler(UnityLayout(-90, 90, 0.25), 721)
        unity = np.full(721, 5.0, dtype=np.float32)
        unity[360] = np.inf          # miss straight ahead (vehicle 0 deg = raw -180 = index 0)
        unity[361] = 41.0            # beyond the T1 maximum (vehicle +0.25 deg = raw -179.75)
        unity[362] = 0.04            # below range_min (vehicle +0.5 deg = raw -179.5)
        ranges, intensities = resampler.resample(unity, np.full(721, 12.0, dtype=np.float32))
        for index in (0, 1, 2, 3, 2159):
            self.assertTrue(math.isinf(ranges[index]), index)
        self.assertEqual(ranges[4], 5.0)             # raw -179.33 = vehicle +0.67 -> sample 363
        self.assertEqual(intensities[4], 12.0)
        self.assertEqual(intensities[0], 0.0)
        with self.assertRaises(ValueError):
            resampler.resample(unity[:-1])

    def test_full_circle_layout_wraps(self):
        layout = UnityLayout(-180, 180, 1.0)
        resampler = ScanResampler(layout, 361, blind_half_deg=0.0)
        self.assertEqual(resampler.covered_fraction, 1.0)
        unity = np.arange(361, dtype=np.float32)   # sample j -> vehicle angle j-180
        ranges, _ = resampler.resample(unity + 1.0, range_max=1000.0)
        self.assertAlmostEqual(ranges[raw_index(0)], 1.0 + 0.0, places=4)      # rear: -180 -> j=0 or 360
        self.assertIn(round(float(ranges[raw_index(0)])), (1, 361))
        self.assertAlmostEqual(ranges[raw_index(180)], 1.0 + 180.0, places=4)  # front
        self.assertAlmostEqual(ranges[raw_index(-90)], 1.0 + 270.0, places=4)  # left
        self.assertAlmostEqual(ranges[raw_index(90)], 1.0 + 90.0, places=4)    # right
        # raw +179.9 deg = vehicle -0.1 deg = sample 180 (nearest)
        self.assertAlmostEqual(ranges[raw_index(179.9)], 1.0 + 180.0, places=4)
        # Default blind sector (+-45.5 deg around raw 0) applies on top of full coverage.
        blind = ScanResampler(layout, 361)
        ranges, _ = blind.resample(unity + 1.0, range_max=1000.0)
        self.assertTrue(math.isinf(ranges[raw_index(45)]) and math.isinf(ranges[raw_index(-45)]))
        self.assertFalse(math.isinf(ranges[raw_index(46)]) or math.isinf(ranges[raw_index(-46)]))
        self.assertAlmostEqual(blind.blind_fraction, 91.0 / 360.0, places=2)

    def test_default_layout_and_positive_minimum(self):
        layout = UnityLayout(0, 359, 1.0)          # LIDAR.cs defaults: Min <= 0 -> sample j = +j deg
        self.assertEqual(layout.step_deg, 1.0)
        resampler = ScanResampler(layout, 360, blind_half_deg=0.0)
        self.assertEqual(resampler.covered_fraction, 1.0)
        unity = np.arange(360, dtype=np.float32) + 1.0
        ranges, _ = resampler.resample(unity, range_max=1000.0)
        self.assertAlmostEqual(ranges[raw_index(90)], 1.0 + 270.0, places=4)   # right = -90 deg = j 270
        self.assertAlmostEqual(ranges[raw_index(-90)], 1.0 + 90.0, places=4)   # left = +90 = j 90
        self.assertAlmostEqual(ranges[raw_index(180)], 1.0, places=4)          # front = j 0
        self.assertAlmostEqual(ranges[raw_index(-179.6)], 1.0, places=4)       # just left of front wraps to j 0
        layout = UnityLayout(45, 135, 1.0)         # Min > 0 -> clockwise: sample j = 45 - j deg
        self.assertEqual(layout.step_deg, -1.0)
        resampler = ScanResampler(layout, 91, blind_half_deg=0.0)
        unity = np.arange(91, dtype=np.float32) + 1.0
        ranges, _ = resampler.resample(unity, range_max=1000.0)
        self.assertAlmostEqual(ranges[raw_index(-135)], 1.0, places=4)         # vehicle +45 = j 0
        self.assertAlmostEqual(ranges[raw_index(135)], 1.0 + 90.0, places=4)   # vehicle -45 = j 90
        self.assertAlmostEqual(ranges[raw_index(180)], 1.0 + 45.0, places=4)   # front = j 45
        self.assertTrue(math.isinf(ranges[raw_index(-90)]))                    # vehicle +90 not covered


class OakTest(unittest.TestCase):
    def test_axes_match_recorded_mounting(self):
        self.assertEqual(body_to_imu([1.0, 2.0, 3.0]), [2.0, -3.0, -1.0])
        gyro, accel = imu_sample([0.0, 0.0, 0.0], [0.0, 0.0, 0.0])
        self.assertEqual(gyro, [0.0, 0.0, 0.0])
        self.assertAlmostEqual(accel[1], -9.81)        # rest: gravity reaction on -y
        self.assertEqual((accel[0], accel[2]), (0.0, 0.0))
        gyro, accel = imu_sample([0.0, 0.0, 0.5], [1.0, 0.2, 0.0])
        self.assertAlmostEqual(gyro[1], -0.5)          # CCW yaw -> negative gyro y (controller: yaw = -gy)
        self.assertAlmostEqual(accel[2], -1.0)         # forward acceleration -> -z
        self.assertAlmostEqual(accel[0], 0.2)          # leftward acceleration -> +x
        _, accel = imu_sample([0, 0, 0], [0.0, 0.0, -9.81], unity_includes_gravity=True)
        self.assertAlmostEqual(accel[1], -9.81)
        gyro, accel = imu_sample([0, 0, 0], [0, 0, 0], gyro_bias=(0.0, 0.0096, 0.0),
                                 accel_bias=(0.0, 0.0, 0.7))
        self.assertAlmostEqual(gyro[1], 0.0096)
        self.assertAlmostEqual(accel[2], 0.7)

    def test_camera_constants(self):
        self.assertEqual(len(CAMERA_INFO['d']), 8)
        self.assertEqual(len(CAMERA_INFO['k']), 9)
        self.assertEqual(len(CAMERA_INFO['p']), 12)
        self.assertEqual(CAMERA_INFO['distortion_model'], 'rational_polynomial')
        self.assertEqual([t[1] for t in STATIC_TRANSFORMS][:2], ['oak', 'oak_imu_frame'])
        for *_, rotation in STATIC_TRANSFORMS:
            self.assertAlmostEqual(sum(v * v for v in rotation), 1.0, places=5)

    def test_jpeg_resize(self):
        import cv2
        small = np.zeros((108, 192, 3), dtype=np.uint8)
        ok, encoded = cv2.imencode('.jpg', small)
        self.assertTrue(ok)
        self.assertEqual(jpeg_dimensions(encoded.tobytes()), (192, 108))
        jpeg, bgr = fit_resolution(encoded.tobytes(), 1280, 720)
        self.assertEqual(jpeg_dimensions(jpeg), (1280, 720))
        self.assertEqual(bgr.shape, (720, 1280, 3))
        same, none = fit_resolution(jpeg, 1280, 720)
        self.assertIs(same, jpeg)
        self.assertIsNone(none)
        with self.assertRaises(ValueError):
            jpeg_dimensions(b'not a jpeg')


class VescTest(unittest.TestCase):
    def test_duty_to_speed_and_erpm(self):
        sim = VescSim()
        self.assertEqual(sim.set_duty(0.5, 0.0), 0.09)             # Jetson vesc_config limit
        self.assertAlmostEqual(sim.target_speed(0.0), 0.09 * 60000 / 4614)
        throttle, steering = sim.update(0.0, 0.0)
        p = sim.p                          # first frame: hold = the initial 0.1 s frame interval
        u = sim.target_speed(0.0) * (1.0 - math.exp(-0.1 / p.motor_tau_sec))     # real-car speed 0.1 s later
        torque = (4 * p.unity_wheel_damping_rate * u / p.unity_wheel_radius_m
                  + p.vehicle_mass_kg * (u / 0.1 + p.unity_linear_drag * u) * p.unity_wheel_radius_m)
        self.assertAlmostEqual(throttle, torque / p.unity_motor_torque_nm)
        self.assertLess(throttle, 1.0)
        self.assertEqual(steering, 0.0)
        throttle, _ = sim.update(1.17, 0.1)              # at the duty's speed: only Unity's losses are paid
        losses = (4 * p.unity_wheel_damping_rate * 1.17 / p.unity_wheel_radius_m
                  + p.vehicle_mass_kg * p.unity_linear_drag * 1.17 * p.unity_wheel_radius_m)
        self.assertAlmostEqual(throttle, losses / p.unity_motor_torque_nm, delta=0.005)
        fields = sim.state_fields()
        self.assertEqual(fields['speed'], round(1.17 * 4614))
        self.assertEqual(fields['duty_cycle'], 0.09)
        self.assertEqual(fields['controller_id'], 19)
        self.assertEqual(fields['voltage_input'], 12.2)
        self.assertIsInstance(fields['displacement'], int)

    def test_tachometer_counts_six_per_electrical_revolution(self):
        sim = VescSim()
        sim.set_duty(0.05, 0.0)
        for i in range(101):
            sim.update(1.0, i * 0.1)          # 1 m/s = 4614 ERPM for 10 s
        self.assertAlmostEqual(sim.displacement, 4614 / 60 * 6 * 10, delta=2.0)
        self.assertAlmostEqual(sim.distance, sim.displacement)
        sim.set_duty(-0.05, 10.0)
        for i in range(101):
            sim.update(-1.0, 10.0 + i * 0.1)
        self.assertAlmostEqual(sim.displacement, 0.0, delta=4.0)
        self.assertAlmostEqual(sim.distance, 2 * 4614, delta=4.0)
        self.assertLess(sim.state_fields()['speed'], 0)

    def test_command_timeout_releases_motor(self):
        sim = VescSim()
        sim.set_duty(0.09, 0.0)
        sim.update(0.5, 0.5)
        self.assertGreater(sim.throttle, 0.0)
        throttle, _ = sim.update(0.5, 1.6)
        self.assertEqual(throttle, 0.0)
        self.assertTrue(sim.timed_out)
        self.assertEqual(sim.state_fields()['duty_cycle'], 0.0)
        sim.set_brake(2.0)
        self.assertEqual(sim.update(0.5, 2.1)[0], 0.0)
        sim.set_speed(4614.0, 3.0)
        self.assertAlmostEqual(sim.target_speed(3.0), 1.0)
        self.assertAlmostEqual(sim.duty_for_report(3.0), 4614.0 / 60000.0)

    def test_duty_zero_stops_and_low_duty_slows(self):
        sim = VescSim()
        p = sim.p
        sim.set_duty(0.0, 0.0)             # duty 0 (buttons released): throttle 0, Unity stops the car at once
        self.assertEqual(sim.update(1.0, 0.0)[0], 0.0)
        self.assertEqual(sim.update(0.0, 0.1)[0], 0.0)
        sim.set_duty(0.03, 0.2)            # duty below the speed: the real-car response downwards
        throttle, _ = sim.update(1.0, 0.3)
        hold = sim.frame_dt
        target = 0.03 * p.erpm_per_duty / p.speed_to_erpm_gain
        u = target + (1.0 - target) * math.exp(-hold / p.motor_tau_sec)
        torque = (4 * p.unity_wheel_damping_rate * u / p.unity_wheel_radius_m
                  + p.vehicle_mass_kg * ((u - 1.0) / hold + p.unity_linear_drag * u) * p.unity_wheel_radius_m)
        self.assertAlmostEqual(throttle, torque / p.unity_motor_torque_nm)
        sim = VescSim(VescParams(unity_wheel_damping_rate=0.0))
        sim.set_duty(0.01, 0.0)            # without Unity's damping the slow-down is reverse torque
        self.assertLess(sim.update(1.0, 0.0)[0], 0.0)

    def test_servo_mapping_matches_v14_7_calibration(self):
        sim = VescSim()
        self.assertEqual(sim.unity_steering(), 0.0)
        sim.set_servo(0.455, 0.0)                     # V14.7 servo_center
        self.assertAlmostEqual(sim.unity_steering(), 0.0)
        sim.set_servo(0.455 - 0.455 * 0.5, 0.0)       # half left: span 0.455 on the left side
        self.assertAlmostEqual(sim.unity_steering(), 0.5)
        sim.set_servo(0.455 + 0.485 * 0.5, 0.0)       # half right: span 0.485 on the right side
        self.assertAlmostEqual(sim.unity_steering(), -0.5)
        sim.set_servo(0.94, 0.0)                      # V14.7 full right
        self.assertAlmostEqual(sim.unity_steering(), -1.0)
        self.assertEqual(sim.set_servo(0.953, 0.0), 0.95)   # driver clip, still full right
        self.assertAlmostEqual(sim.unity_steering(), -1.0)
        self.assertEqual(sim.set_servo(-0.027, 0.0), 0.0)   # full left
        self.assertAlmostEqual(sim.unity_steering(), 1.0)
        params = VescParams(max_steer_deg=15.0)
        sim = VescSim(params)
        sim.set_servo(0.455 - 0.455 * 0.9, 0.0)   # 90 % deflection = 13.5 deg of a 30 deg Unity limit
        self.assertAlmostEqual(sim.unity_steering(), 0.45)


class IntervalReplayTest(unittest.TestCase):
    def test_cycles_recorded_intervals(self):
        replay = IntervalReplay([0.1, 0.2, 0.3])
        self.assertEqual([replay.next() for _ in range(5)], [0.1, 0.2, 0.3, 0.1, 0.2])
        with self.assertRaises(ValueError):
            IntervalReplay([0.1, -0.2])
        with self.assertRaises(ValueError):
            IntervalReplay([])

    def test_loads_bag_timing_file(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'timing.json'
            path.write_text(json.dumps({'bag': 'b', 'topics': {'/sensors/core': {'intervals_sec': [0.05, 0.5]}}}))
            replay = IntervalReplay.load(str(path), '/sensors/core')
            self.assertEqual(replay.next(), 0.05)
            self.assertIn('b /sensors/core', replay.summary())
            with self.assertRaises(ValueError):
                IntervalReplay.load(str(path), '/joy')

    def test_shipped_recording_matches_the_car(self):
        shipped = Path(__file__).resolve().parent.parent / 'config' / 'bag_intervals_drive30s_193809.json'
        vesc = IntervalReplay.load(str(shipped), '/sensors/core')
        joy = IntervalReplay.load(str(shipped), '/joy')
        self.assertEqual(len(vesc.intervals), 146)                      # 147 messages in 28.7 s
        self.assertAlmostEqual(len(vesc.intervals) / sum(vesc.intervals), 5.2, delta=0.3)
        self.assertGreater(max(vesc.intervals), 1.0)                     # the recorded 1.07 s pause
        self.assertAlmostEqual(len(joy.intervals) / sum(joy.intervals), 46.5, delta=1.0)


class CameraModelTest(unittest.TestCase):
    OAK = dict(fx=986.9, fy=986.6, cx=659.29, cy=350.18, width=1280, height=720,
               height_m=0.21, pitch_deg=1.74, forward_m=0.291, lateral_m=0.079, yaw_deg=-1.40)

    def test_pixel_ray_round_trip_on_the_floor(self):
        cam = PinholeCamera(**self.OAK)
        u = np.array([100.0, 640.0, 1200.0, 659.29])
        v = np.array([700.0, 500.0, 400.0, 600.0])
        pts = cam.ground_points(u, v)
        self.assertTrue(np.allclose(pts[:, 2], 0.0, atol=1e-9))
        uu, vv, ok = cam.vehicle_to_pixel(pts)
        self.assertTrue(ok.all())
        self.assertTrue(np.allclose(uu, u, atol=1e-6) and np.allclose(vv, v, atol=1e-6))

    def test_matches_the_fitted_simcamera_formula(self):
        # yaw -1.40 = lens turned right: a floor point straight ahead of the lens appears LEFT of cx
        cam = PinholeCamera(**self.OAK)
        u, v, ok = cam.vehicle_to_pixel(np.array([[2.291, 0.079, 0.0]]))
        self.assertTrue(ok[0])
        self.assertAlmostEqual(u[0], 659.29 - 986.9 * math.tan(math.radians(1.40)), delta=0.5)
        self.assertAlmostEqual(v[0], 350.18 + 986.6 * math.tan(math.atan2(0.21, 2.0) - math.radians(1.74)), delta=0.5)

    def test_identity_reprojection(self):
        cam = PinholeCamera(**dict(self.OAK, width=160, height=90, fx=123.0, fy=123.0, cx=80.0, cy=45.0))
        mx, my, covered = reprojection_maps(cam, cam)
        u, v = np.meshgrid(np.arange(160), np.arange(90))
        self.assertGreater(covered, 0.99)                                   # edge pixels: float rounding
        self.assertLess(np.abs(mx - u).max(), 1e-3)
        self.assertLess(np.abs(my - v).max(), 1e-3)

    def test_unity_driver_eye_covers_the_oak_view(self):
        unity = PinholeCamera.from_vertical_fov(60.0, 1280, 720, height_m=0.18, pitch_deg=6.95, forward_m=0.2785)
        oak = PinholeCamera(**self.OAK)
        mx, my, covered = reprojection_maps(unity, oak)
        self.assertGreater(covered, 0.999)
        # a floor point lands on the same spot in the rendered OAK image as in the OAK model
        pt = np.array([[1.5, 0.3, 0.0]])
        uo, vo, _ = oak.vehicle_to_pixel(pt)
        uu, vu, _ = unity.vehicle_to_pixel(pt)
        self.assertAlmostEqual(float(mx[int(round(vo[0])), int(round(uo[0]))]), uu[0], delta=1.5)
        self.assertAlmostEqual(float(my[int(round(vo[0])), int(round(uo[0]))]), vu[0], delta=1.5)


class HomographyCameraTest(unittest.TestCase):
    MEASURED = [-4.727327277118494e-05, 0.00018523740565265574, -0.6925056081544922,
                0.0006943360503972922, -5.588373826117591e-06, -0.44456722659750103,
                7.213697955027895e-05, -0.003515153553542623, 1.0]       # sim_sensors.yaml oak_homography

    @staticmethod
    def floor_homography(cam, front_axle):
        """Pixel -> floor (front-axle frame) homography of a pinhole camera, from 4 floor points (DLT)."""
        floor = [(0.8, 0.4), (0.8, -0.4), (2.5, 1.0), (2.5, -1.0)]
        u, v, ok = cam.vehicle_to_pixel(np.array([[x, y, 0.0] for x, y in floor]))
        assert ok.all()
        rows, rhs = [], []
        for (x, y), uu, vv in zip(floor, u, v):
            X = x - front_axle
            rows.append([uu, vv, 1, 0, 0, 0, -uu * X, -vv * X]); rhs.append(X)
            rows.append([0, 0, 0, uu, vv, 1, -uu * y, -vv * y]); rhs.append(y)
        h = np.linalg.solve(np.array(rows), np.array(rhs))
        return np.append(h, 1.0).reshape(3, 3)

    def test_matches_the_pinhole_it_was_built_from_including_the_sky(self):
        pin = PinholeCamera(**CameraModelTest.OAK)
        from f1tenth_sim_sensors.camera_model import HomographyCamera
        hom = HomographyCamera(self.floor_homography(pin, 0.32), 1280, 720, 0.32, pin.pos)
        u, v = np.meshgrid(np.arange(0, 1280, 37.0), np.arange(0, 720, 23.0))
        a = pin.ground_points(u.ravel(), v.ravel())
        b = hom.ground_points(u.ravel(), v.ravel())
        self.assertLess(np.abs(a - b).max(), 1e-6 * 1000)                  # 1 mm at the 1 km sky points
        floor = a[:, 2] < 1e-9
        self.assertTrue(floor.any() and (~floor).any())                    # both floor and sky pixels tested
        self.assertLess(np.abs(a[floor] - b[floor]).max(), 1e-6)
        self.assertAlmostEqual(hom.horizon_row(pin.cx), pin.horizon_row(), delta=0.5)   # yaw is small

    def test_measured_oak(self):
        from f1tenth_sim_sensors.camera_model import HomographyCamera
        oak = HomographyCamera(self.MEASURED, 1280, 720, 0.32, [0.280, 0.005, 0.198])
        # bottom-centre pixel: 0.398 m ahead of the front axle (2026-11-12 BEV), i.e. 0.718 m from the rear axle
        p = oak.ground_points(np.array([640.0]), np.array([719.0]))[0]
        self.assertAlmostEqual(p[0], 0.718, delta=0.002)
        self.assertAlmostEqual(p[1], 0.003, delta=0.002)
        self.assertEqual(p[2], 0.0)
        u, v = oak.floor_to_pixel(np.array([[p[0], p[1]]]))
        self.assertAlmostEqual(u[0], 640.0, delta=1e-6)
        self.assertAlmostEqual(v[0], 719.0, delta=1e-6)
        self.assertAlmostEqual(oak.horizon_row(640), 297.6, delta=0.5)
        self.assertGreater(oak.horizon_row(1279) - oak.horizon_row(0), 20)     # ~1.2 deg roll
        # above the horizon: a far point above the floor, continuous with the rows just below it
        sky = oak.ground_points(np.array([640.0]), np.array([200.0]))[0]
        self.assertGreater(sky[2], 1.0)
        below, above = oak.ground_points(np.array([640.0, 640.0]), np.array([oak.horizon_row(640) + 0.5,
                                                                               oak.horizon_row(640) - 0.5]))
        d1, d2 = below - oak.pos, above - oak.pos
        self.assertLess(math.degrees(math.acos(np.dot(d1, d2) / np.linalg.norm(d1) / np.linalg.norm(d2))), 0.2)

    def test_unity_bridge_camera_covers_the_measured_oak(self):
        from f1tenth_sim_sensors.camera_model import HomographyCamera
        unity = PinholeCamera.from_vertical_fov(60.0, 1280, 720, height_m=0.18, pitch_deg=6.95, forward_m=0.2785)
        oak = HomographyCamera(self.MEASURED, 1280, 720, 0.32, [0.280, 0.005, 0.198])
        mx, my, covered = reprojection_maps(unity, oak)
        self.assertGreater(covered, 0.999)
        # a floor point lands on the measured pixel of the rendered OAK image
        pt = np.array([[1.5, 0.3, 0.0]])
        uo, vo = oak.floor_to_pixel(pt)
        uu, vu, _ = unity.vehicle_to_pixel(pt)
        self.assertAlmostEqual(float(mx[int(round(vo[0])), int(round(uo[0]))]), uu[0], delta=1.5)
        self.assertAlmostEqual(float(my[int(round(vo[0])), int(round(uo[0]))]), vu[0], delta=1.5)

    def test_rejects_bad_input(self):
        from f1tenth_sim_sensors.camera_model import HomographyCamera
        with self.assertRaises(ValueError):
            HomographyCamera(np.zeros(9), 1280, 720, 0.32, [0.28, 0.0, 0.2])
        with self.assertRaises(ValueError):
            HomographyCamera(self.MEASURED, 1280, 720, 0.32, [0.28, 0.0, -0.2])
        with self.assertRaises(ValueError):
            HomographyCamera(self.MEASURED, 1280, 720, 0.32, [2.0, 0.0, 0.2])     # lens ahead of the floor it sees


class DelayLineTest(unittest.TestCase):
    def test_runs_in_time_order_after_the_delay(self):
        import time
        line = DelayLine()
        out = []
        t0 = time.monotonic()
        line.at(t0 + 0.06, lambda: out.append(('b', time.monotonic() - t0)))
        line.at(t0 + 0.03, lambda: out.append(('a', time.monotonic() - t0)))
        time.sleep(0.12)
        line.close()
        self.assertEqual([k for k, _ in out], ['a', 'b'])
        self.assertAlmostEqual(out[0][1], 0.03, delta=0.01)
        self.assertAlmostEqual(out[1][1], 0.06, delta=0.01)


def tiny_state_dict(rng):
    """Random weights with the checkpoint's layout but few channels (8/16/32)."""
    sd, chans = {}, {'enc1': (3, 8), 'enc2': (8, 16), 'bottleneck': (16, 32), 'dec2': (32, 16), 'dec1': (16, 8)}
    for name, (cin, cout) in chans.items():
        sd[f'{name}.depthwise.weight'] = rng.normal(0, 0.5, (cin, 1, 3, 3)).astype(np.float32)
        sd[f'{name}.depthwise.bias'] = rng.normal(0, 0.1, cin).astype(np.float32)
        sd[f'{name}.pointwise.weight'] = rng.normal(0, 0.5, (cout, cin, 1, 1)).astype(np.float32)
        sd[f'{name}.pointwise.bias'] = rng.normal(0, 0.1, cout).astype(np.float32)
        sd[f'{name}.bn.weight'] = rng.uniform(0.5, 1.5, cout).astype(np.float32)
        sd[f'{name}.bn.bias'] = rng.normal(0, 0.1, cout).astype(np.float32)
        sd[f'{name}.bn.running_mean'] = rng.normal(0, 0.1, cout).astype(np.float32)
        sd[f'{name}.bn.running_var'] = rng.uniform(0.5, 1.5, cout).astype(np.float32)
    sd['up2.weight'] = rng.normal(0, 0.3, (32, 16, 2, 2)).astype(np.float32)
    sd['up2.bias'] = rng.normal(0, 0.1, 16).astype(np.float32)
    sd['up1.weight'] = rng.normal(0, 0.3, (16, 8, 2, 2)).astype(np.float32)
    sd['up1.bias'] = rng.normal(0, 0.1, 8).astype(np.float32)
    sd['final_conv.weight'] = rng.normal(0, 0.3, (1, 8, 1, 1)).astype(np.float32)
    sd['final_conv.bias'] = np.zeros(1, np.float32)
    return sd


class LaneUNetTest(unittest.TestCase):
    def test_onnx_writer_matches_the_numpy_reference(self):
        import cv2
        rng = np.random.default_rng(1)
        sd = tiny_state_dict(rng)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'tiny.onnx'
            path.write_bytes(lane_unet.onnx_bytes(sd, 32, 16))
            net = cv2.dnn.readNetFromONNX(str(path))
            x = rng.random((3, 16, 32), dtype=np.float32)
            net.setInput(x[None])
            got = net.forward().reshape(16, 32)
        ref = lane_unet.UNetReference(sd).prob(x)
        self.assertGreater(float(ref.std()), 1e-3)                         # not saturated
        self.assertLess(float(np.abs(got - ref).max()), 1e-4)

    def test_restricted_loader_refuses_code(self):
        import pickle
        import zipfile

        class Evil:
            def __reduce__(self):
                return (print, ('executed',))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'evil.pt'
            with zipfile.ZipFile(path, 'w') as z:
                z.writestr('evil/data.pkl', pickle.dumps({'model_state_dict': Evil()}))
            with self.assertRaises(pickle.UnpicklingError):
                lane_unet.read_state_dict(str(path))

    def test_shipped_model_marks_white_tape_as_lane(self):
        shipped = Path(__file__).resolve().parent.parent / 'models' / 'lane_unet.onnx'
        if not shipped.exists():
            self.skipTest('models/lane_unet.onnx not built')
        import cv2
        img = np.full((720, 1280, 3), 70, np.uint8)                        # grey floor
        cv2.line(img, (200, 719), (600, 380), (255, 255, 255), 14)         # white tape
        mask = lane_unet.LaneUNet(str(shipped)).mask(img)
        self.assertEqual(mask.shape, (128, 224))
        tape = np.zeros((720, 1280), np.uint8)
        cv2.line(tape, (200, 719), (600, 380), 255, 60)
        near = cv2.resize(tape, (224, 128)) > 0
        lane = mask > 0
        self.assertGreater(np.count_nonzero(lane & near), 20)              # finds the tape
        self.assertLess(np.count_nonzero(lane & ~near), np.count_nonzero(lane & near))   # mostly there


class IpcTest(unittest.TestCase):
    def test_frames_both_directions_and_limits(self):
        with tempfile.TemporaryDirectory(prefix='f1tenth-ipc-') as folder:
            path = Path(folder) / 'node.sock'
            server = ipc.FrameServer(path)
            try:
                with self.assertRaises(RuntimeError):
                    ipc.FrameServer(path)          # a live server must not be replaced
                client = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
                client.connect(str(path))
                frame = {'type': 'lidar', 'vehicle_id': 1, 'ranges': 'x' * 1000, 'received_monotonic': 1.0}
                payload = ipc.encode_frame(frame)
                client.sendall(payload[:3])         # partial header first
                self.assertEqual(server.poll(), [])
                client.sendall(payload[3:] + payload)
                frames = server.poll()
                self.assertEqual(frames, [frame, frame])
                self.assertEqual(server.frames_received, 2)
                self.assertEqual(server.send({'type': 'command', 'throttle': 0.25}), 1)
                client.settimeout(2)
                head = client.recv(4)
                size = struct.unpack('!I', head)[0]
                self.assertEqual(json.loads(client.recv(size)), {'type': 'command', 'throttle': 0.25})
                client.sendall(struct.pack('!I', ipc.MAX_FRAME_BYTES + 1))
                server.poll()
                self.assertEqual(server.client_count, 0)
                self.assertEqual(server.decode_errors, 1)
                client.close()
            finally:
                server.close()
            self.assertFalse(path.exists())
            # a stale socket file left behind by a crashed node is replaced
            socket.socket(socket.AF_UNIX, socket.SOCK_STREAM).bind(str(path))
            server = ipc.FrameServer(path)
            server.close()


if __name__ == '__main__':
    unittest.main()
