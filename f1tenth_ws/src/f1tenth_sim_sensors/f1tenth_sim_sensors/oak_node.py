"""Independent ROS 2 node publishing the OAK-D Lite topics of the real car from Unity telemetry.

Virtual OAK (camera_mode: virtual_oak, default)
  The Unity bridge camera ("Driver's Eye -for save": vertical FOV 60, 1280x720) is not the
  OAK. Every frame is re-rendered as the real OAK would see it by looking up each OAK pixel's
  floor point in the Unity image (camera_model.py). oak_model selects that OAK:
    homography (default) - the floor homography measured on the car on 2026-11-12
                           (bev_3m_20261112/bev_config.json, front-axle frame)
    pinhole              - the 2026-11-10 pinhole fit (fx 986.9, 0.21 m high, 1.74 deg down,
                           0.291 m ahead of the rear axle, 0.079 m left, yaw -1.40 deg)
  The controller's own calibration is not read: if it differs from the OAK chosen here, its
  lane points land where they would land on the car. The OAK's on-device lane UNet is run on
  that view (lane_unet.py: the user's PyTorch checkpoint as ONNX, OpenCV DNN) and published
  like camera_node does: /oak/nn/lane_mask mono8 224x128, 255 = lane, stamp = capture time.

Timing (what the real car shows the controller)
  Each Unity frame gets a capture time = receiver arrival - unity_capture_delay_sec. Messages
  are stamped with that capture time and published after the real latency:
    RGB (+camera_info)  image_max_rate_hz 30 Hz,  rgb_latency_sec 0.0645  (bag drive30s_*)
    lane mask           nn_rate_hz 20.7 Hz,       nn_latency_sec 0.160    (OAK 224x128 + depth, oak_nn_eval)
    IMU                 one sample per Unity frame, imu_latency_sec 0.0106 (bag drive30s_*)
  The camera and NN run on their own clocks and take the newest Unity frame, like the real
  sensor sampling the scene. If the PC is slower than the latency allows, the message goes
  out late and the status line counts it.
"""
from array import array
import base64
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
from pathlib import Path
import signal
import threading
import time

import numpy as np
import rclpy
import rclpy.time
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, Imu
from tf2_ros import StaticTransformBroadcaster

from .camera_model import HomographyCamera, PinholeCamera, reprojection_maps
from .common import DelayLine, RateLimitedLog, packet_for_vehicle, parse_vector, recorded_qos, ros_time_ns
from .ipc import FrameServer
from .oak_model import (CAMERA_INFO, COMPRESSED_FORMAT, GRAVITY, IMAGE_HEIGHT, IMAGE_WIDTH,
                        IMU_FRAME_ID, RAW_ENCODING, RGB_OPTICAL_FRAME_ID, STATIC_TRANSFORMS,
                        decode_bgr, imu_sample)


# 2026-11-12 floor calibration of the real OAK (1112.zip bev_3m_20261112/bev_config.json H_image_to_ground),
# also the default when the node runs without sim_sensors.yaml.
MEASURED_OAK_HOMOGRAPHY = [-4.727327277118494e-05, 0.00018523740565265574, -0.6925056081544922,
                           0.0006943360503972922, -5.588373826117591e-06, -0.44456722659750103,
                           7.213697955027895e-05, -0.003515153553542623, 1.0]


def byte_array(data):
    out = array('B')
    out.frombytes(data)
    return out


@dataclass
class Frame:
    seq: int
    image_b64: str
    capture_mono: float
    stamp_ns: int


class SimOak(Node):
    def __init__(self):
        super().__init__('sim_oak')
        dp = self.declare_parameter
        dp('socket_path', str(Path.home() / '.cache/f1tenth-sim/oak.sock'))
        dp('vehicle_id', 1)
        dp('imu_topic', '/oak/imu/data')
        dp('imu_frame_id', IMU_FRAME_ID)
        dp('image_topic', '/oak/rgb/image_raw')
        dp('camera_info_topic', '/oak/rgb/camera_info')
        dp('camera_frame_id', RGB_OPTICAL_FRAME_ID)
        dp('publish_compressed_image', True)
        dp('publish_raw_image', True)
        dp('image_width', IMAGE_WIDTH)
        dp('image_height', IMAGE_HEIGHT)
        dp('resize_to_recorded', True)
        dp('jpeg_quality', 90)
        dp('image_max_rate_hz', 30.0)                     # recorded camera rate
        dp('gravity_mps2', GRAVITY)
        dp('unity_includes_gravity', False)               # IMU.cs GravityCompensation=true sends no gravity
        dp('gyro_bias_radps', [0.0, 0.0, 0.0])
        dp('accel_bias_mps2', [0.0, 0.0, 0.0])
        dp('publish_tf_static', True)
        dp('distortion_model', CAMERA_INFO['distortion_model'])
        dp('camera_d', CAMERA_INFO['d'])
        dp('camera_k', CAMERA_INFO['k'])
        dp('camera_r', CAMERA_INFO['r'])
        dp('camera_p', CAMERA_INFO['p'])
        dp('poll_rate_hz', 200.0)
        dp('input_timeout_sec', 1.0)
        # ---- view: Unity bridge camera -> real OAK ----
        dp('camera_mode', 'virtual_oak')                  # virtual_oak | unity (Unity image as is)
        dp('unity_fov_deg', 60.0)                         # "Driver's Eye -for save", vertical FOV
        dp('unity_camera_height_m', 0.180)                # lens above the floor with the car at rest
        dp('unity_camera_pitch_deg', 6.95)                # 5.21 mount + 1.74 body nose-down at rest
        dp('unity_camera_forward_m', 0.2785)              # ahead of the rear axle
        dp('unity_camera_lateral_m', 0.0)
        dp('unity_camera_yaw_deg', 0.0)
        dp('oak_model', 'homography')                     # homography (measured 2026-11-12) | pinhole (oak_fx ...)
        dp('oak_homography', MEASURED_OAK_HOMOGRAPHY)     # image (1280x720, rotated) -> floor, front-axle frame
        dp('oak_homography_front_axle_m', 0.32)           # front axle ahead of the rear axle
        dp('oak_homography_lens_m', [0.280, 0.005, 0.198])  # lens x, y, z (rear-axle frame); rays above the floor only
        dp('oak_fx', 986.9)                               # 2026-11-10 fitted real OAK (pinhole)
        dp('oak_fy', 986.6)
        dp('oak_cx', 659.29)
        dp('oak_cy', 350.18)
        dp('oak_height_m', 0.21)
        dp('oak_pitch_deg', 1.74)
        dp('oak_forward_m', 0.291)
        dp('oak_lateral_m', 0.079)
        dp('oak_yaw_deg', -1.40)
        # ---- timing ----
        dp('unity_capture_delay_sec', 0.015)              # Unity capture -> receiver arrival (JPEG encode + socket)
        dp('rgb_latency_sec', 0.0645)
        dp('imu_latency_sec', 0.0106)
        # ---- on-device lane network ----
        dp('nn_enable', True)
        dp('nn_model', 'lane_unet.onnx')                  # bare name -> share/f1tenth_sim_sensors/models
        dp('nn_rate_hz', 20.7)
        dp('nn_latency_sec', 0.160)
        dp('nn_threshold', 0.9)
        dp('nn_lane_is_low', True)
        dp('nn_input_width', 224)
        dp('nn_input_height', 128)
        dp('nn_threads', 4)
        dp('nn_mask_topic', '/oak/nn/lane_mask')
        # 차선일 정도 영상 (mono8, 255 = 1): 출력이 nn_threshold 이하(= 마스크의 차선)이면 1, 1 에 가까울수록 0.
        # 실차 camera_node 는 마스크만 낸다 - 이 토픽은 시뮬레이터가 확률을 그대로 넘기는 것. '' = 안 냄
        dp('nn_prob_topic', '/oak/nn/lane_prob')
        dp('status_period_sec', 5.0)

        gp = lambda name: self.get_parameter(name).value  # noqa: E731
        self.vehicle_id = int(gp('vehicle_id'))
        self.imu_frame_id = str(gp('imu_frame_id'))
        self.camera_frame_id = str(gp('camera_frame_id'))
        self.width, self.height = int(gp('image_width')), int(gp('image_height'))
        self.resize = bool(gp('resize_to_recorded'))
        self.jpeg_quality = int(gp('jpeg_quality'))
        self.rgb_rate = float(gp('image_max_rate_hz'))
        self.gravity = float(gp('gravity_mps2'))
        self.unity_includes_gravity = bool(gp('unity_includes_gravity'))
        self.gyro_bias = [float(v) for v in gp('gyro_bias_radps')]
        self.accel_bias = [float(v) for v in gp('accel_bias_mps2')]
        self.input_timeout = float(gp('input_timeout_sec'))
        self.mode = str(gp('camera_mode')).strip().lower()
        self.capture_delay = float(gp('unity_capture_delay_sec'))
        self.rgb_latency, self.imu_latency = float(gp('rgb_latency_sec')), float(gp('imu_latency_sec'))
        self.nn_enable = bool(gp('nn_enable'))
        self.nn_rate, self.nn_latency = float(gp('nn_rate_hz')), float(gp('nn_latency_sec'))
        poll_rate = float(gp('poll_rate_hz'))
        camera = {key: [float(v) for v in gp('camera_' + key)] for key in ('d', 'k', 'r', 'p')}
        if (self.vehicle_id < 1 or self.width < 1 or self.height < 1 or not 1 <= self.jpeg_quality <= 100
                or self.rgb_rate <= 0 or self.nn_rate <= 0 or self.mode not in ('virtual_oak', 'unity')):
            raise ValueError('invalid vehicle_id, image size, jpeg_quality, rates or camera_mode')
        if (len(self.gyro_bias) != 3 or len(self.accel_bias) != 3 or len(camera['k']) != 9
                or len(camera['r']) != 9 or len(camera['p']) != 12 or poll_rate <= 0
                or self.input_timeout <= 0 or not math.isfinite(self.gravity)
                or not all(0.0 <= v < 1.0 for v in (self.capture_delay, self.rgb_latency, self.imu_latency, self.nn_latency))):
            raise ValueError('invalid bias, camera matrix, rate, timeout or latency parameters')

        self.oak_model = str(gp('oak_model')).strip().lower()
        if self.oak_model == 'homography':
            homography = [float(v) for v in gp('oak_homography')]
            lens = [float(v) for v in gp('oak_homography_lens_m')]
            if len(homography) != 9 or len(lens) != 3:
                raise ValueError('oak_homography needs 9 values and oak_homography_lens_m 3')
            self.oak = HomographyCamera(homography, self.width, self.height,
                                        float(gp('oak_homography_front_axle_m')), lens)
            oak_view = (f'measured homography (horizon row {self.oak.horizon_row():.0f}, '
                        f'lens {lens[0]:g}/{lens[1]:g}/{lens[2]:g} m)')
        elif self.oak_model == 'pinhole':
            self.oak = PinholeCamera(float(gp('oak_fx')), float(gp('oak_fy')), float(gp('oak_cx')), float(gp('oak_cy')),
                                     self.width, self.height, float(gp('oak_height_m')), float(gp('oak_pitch_deg')),
                                     float(gp('oak_forward_m')), float(gp('oak_lateral_m')), float(gp('oak_yaw_deg')))
            oak_view = f'pinhole fx {self.oak.fx:g} h {self.oak.pos[2]:g} m pitch {gp("oak_pitch_deg"):g} deg'
        else:
            raise ValueError('oak_model must be homography or pinhole')
        self.unity_mount = dict(height_m=float(gp('unity_camera_height_m')), pitch_deg=float(gp('unity_camera_pitch_deg')),
                                forward_m=float(gp('unity_camera_forward_m')), lateral_m=float(gp('unity_camera_lateral_m')),
                                yaw_deg=float(gp('unity_camera_yaw_deg')))
        self.unity_fov = float(gp('unity_fov_deg'))
        self.maps = None                                   # (unity_w, unity_h, map_x, map_y)

        self.camera_info = CameraInfo()
        self.camera_info.header.frame_id = self.camera_frame_id
        self.camera_info.width, self.camera_info.height = self.width, self.height
        self.camera_info.distortion_model = str(gp('distortion_model'))
        self.camera_info.d, self.camera_info.k = camera['d'], camera['k']
        self.camera_info.r, self.camera_info.p = camera['r'], camera['p']

        self.unet = None
        if self.nn_enable:
            from .lane_unet import LaneUNet
            path = self._model_path(str(gp('nn_model')))
            self.unet = LaneUNet(path, int(gp('nn_input_width')), int(gp('nn_input_height')),
                                 float(gp('nn_threshold')), bool(gp('nn_lane_is_low')), int(gp('nn_threads')))
            self.nn_path = path

        self.server = FrameServer(Path(str(gp('socket_path'))).expanduser())
        qos = recorded_qos()
        self.imu_pub = self.create_publisher(Imu, str(gp('imu_topic')), qos)
        image_topic = str(gp('image_topic'))
        self.compressed_pub = (self.create_publisher(CompressedImage, image_topic + '/compressed', qos)
                               if bool(gp('publish_compressed_image')) else None)
        self.raw_pub = self.create_publisher(Image, image_topic, qos) if bool(gp('publish_raw_image')) else None
        self.info_pub = self.create_publisher(CameraInfo, str(gp('camera_info_topic')), qos)
        self.mask_pub = self.create_publisher(Image, str(gp('nn_mask_topic')), qos) if self.unet else None
        prob_topic = str(gp('nn_prob_topic')).strip()
        self.prob_pub = self.create_publisher(Image, prob_topic, qos) if (self.unet and prob_topic) else None
        self.tf_broadcaster = None
        if bool(gp('publish_tf_static')):
            self.tf_broadcaster = StaticTransformBroadcaster(self)
            self.tf_broadcaster.sendTransform(self._static_transforms())

        self.delay = DelayLine('sim_oak-delay')
        self.pool = ThreadPoolExecutor(max_workers=2, thread_name_prefix='sim_oak')
        self.lock = threading.Lock()
        self.latest = None                                 # newest Frame
        self.seq = 0
        self.view_cache = (None, None)                     # (seq, OAK-view BGR)
        self.last_rgb_seq = self.last_nn_seq = -1
        self.busy = {'rgb': False, 'nn': False}
        self.last_stamp = {'imu': 0, 'rgb': 0, 'nn': 0}
        self.stats = {'frames': 0, 'rgb': 0, 'nn': 0, 'nn_ms': 0.0, 'view_ms': 0.0, 'skipped_busy': 0, 'no_new_frame': 0}
        self.timer = self.create_timer(1.0 / poll_rate, self._tick)
        self.rgb_timer = self.create_timer(1.0 / self.rgb_rate, self._rgb_clock)
        self.nn_timer = self.create_timer(1.0 / self.nn_rate, self._nn_clock) if self.unet else None
        self.status_timer = self.create_timer(float(gp('status_period_sec')), self._report)
        self.log = RateLimitedLog(self.get_logger())
        self._last_input = None
        self._status = None
        topics = [self.imu_pub.topic_name, self.info_pub.topic_name]
        topics += [p.topic_name for p in (self.compressed_pub, self.raw_pub, self.mask_pub, self.prob_pub) if p is not None]
        view = (f'virtual OAK {oak_view} '
                f'from Unity FOV {self.unity_fov:g} h {self.unity_mount["height_m"]:g} m pitch {self.unity_mount["pitch_deg"]:g} deg'
                if self.mode == 'virtual_oak' else 'Unity image as is')
        nn = (f'lane NN {Path(self.nn_path).name} {self.nn_rate:g} Hz / {1000 * self.nn_latency:.0f} ms'
              if self.unet else 'lane NN off')
        self.get_logger().info(
            f'Publishing {", ".join(topics)}; {view}; RGB {self.rgb_rate:g} Hz / {1000 * self.rgb_latency:.1f} ms, '
            f'IMU / {1000 * self.imu_latency:.1f} ms, {nn}; input={self.server.path}')

    # ---- setup helpers ---------------------------------------------------------------
    @staticmethod
    def _model_path(name):
        path = Path(name).expanduser()
        if path.is_absolute() or path.exists():
            return str(path)
        from ament_index_python.packages import get_package_share_directory
        return str(Path(get_package_share_directory('f1tenth_sim_sensors')) / 'models' / name)

    def _static_transforms(self):
        stamp = self.get_clock().now().to_msg()
        transforms = []
        for parent, child, translation, rotation in STATIC_TRANSFORMS:
            t = TransformStamped()
            t.header.stamp = stamp
            t.header.frame_id = parent
            t.child_frame_id = child
            t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = translation
            (t.transform.rotation.x, t.transform.rotation.y,
             t.transform.rotation.z, t.transform.rotation.w) = rotation
            transforms.append(t)
        return transforms

    def _stamp(self, name, mono):
        """ROS stamp (msg) of a monotonic capture instant, strictly increasing per stream."""
        ns = max(ros_time_ns(self.get_clock(), mono), self.last_stamp[name] + 1000)
        self.last_stamp[name] = ns
        return rclpy.time.Time(nanoseconds=ns).to_msg()

    # ---- input -----------------------------------------------------------------------
    def _tick(self):
        if not rclpy.ok():
            return
        try:
            frames = self.server.poll()
        except OSError as error:
            self.log.warn('poll', f'OAK IPC error: {error}')
            frames = []
        now = time.monotonic()
        for frame in frames:
            try:
                packet = packet_for_vehicle(frame, self.vehicle_id)
            except (ValueError, KeyError, TypeError) as error:
                self.log.warn('packet', f'Invalid OAK packet ignored: {error}')
                continue
            if packet is None or packet.get('type', 'oak') != 'oak':
                continue
            self._last_input = now
            capture = float(packet.get('received_monotonic', now)) - self.capture_delay
            try:
                self._schedule_imu(packet, capture)
            except (ValueError, KeyError, TypeError) as error:
                self.log.warn('imu', f'Unity IMU sample rejected: {error}')
            if packet.get('image'):
                with self.lock:
                    self.seq += 1
                    self.latest = Frame(self.seq, packet['image'], capture, 0)
                    self.stats['frames'] += 1
        status = ('waiting' if self._last_input is None else
                  'stale' if now - self._last_input > self.input_timeout else 'active')
        if status != self._status:
            self.get_logger().info(f'OAK telemetry: {status}' + ('; nothing published' if status != 'active' else ''))
            self._status = status

    def _schedule_imu(self, packet, capture):
        if 'angular_velocity' not in packet or 'linear_acceleration' not in packet:
            return
        gyro, accel = imu_sample(parse_vector(packet['angular_velocity'], 3),
                                 parse_vector(packet['linear_acceleration'], 3),
                                 self.gravity, self.unity_includes_gravity, self.gyro_bias, self.accel_bias)
        message = Imu()
        message.header.stamp = self._stamp('imu', capture)
        message.header.frame_id = self.imu_frame_id
        message.orientation.w = 1.0  # the recorded driver publishes the identity quaternion
        message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z = gyro
        message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z = accel
        self.delay.at(capture + self.imu_latency, lambda m=message: self.imu_pub.publish(m))

    # ---- camera / NN clocks ------------------------------------------------------------
    def _take(self, kind):
        with self.lock:
            frame = self.latest
            last = self.last_rgb_seq if kind == 'rgb' else self.last_nn_seq
            if frame is None or frame.seq == last:
                if frame is not None:
                    self.stats['no_new_frame'] += 1
                return None
            if self.busy[kind]:
                self.stats['skipped_busy'] += 1
                return None
            self.busy[kind] = True
            if kind == 'rgb':
                self.last_rgb_seq = frame.seq
            else:
                self.last_nn_seq = frame.seq
            return frame

    def _rgb_clock(self):
        if self.compressed_pub is None and self.raw_pub is None:
            return
        frame = self._take('rgb')
        if frame is not None:
            self.pool.submit(self._guard, 'rgb', self._rgb_job, frame)

    def _nn_clock(self):
        frame = self._take('nn')
        if frame is not None:
            self.pool.submit(self._guard, 'nn', self._nn_job, frame)

    def _guard(self, kind, job, frame):
        try:
            job(frame)
        except Exception as error:  # noqa: BLE001 - keep the clocks running on a bad frame
            self.log.warn(kind, f'{kind} frame failed: {error}')
        finally:
            with self.lock:
                self.busy[kind] = False

    def _view(self, frame):
        """OAK-view BGR image of a frame (computed once per frame, shared by RGB and NN)."""
        with self.lock:
            seq, image = self.view_cache
            if seq == frame.seq:
                return image
        t0 = time.perf_counter()
        import cv2
        src = decode_bgr(base64.b64decode(frame.image_b64, validate=True))
        if self.mode == 'unity':
            out = src if src.shape[1::-1] == (self.width, self.height) else cv2.resize(
                src, (self.width, self.height), interpolation=cv2.INTER_AREA)
        else:
            h, w = src.shape[:2]
            if self.maps is None or self.maps[:2] != (w, h):
                unity = PinholeCamera.from_vertical_fov(self.unity_fov, w, h, **self.unity_mount)
                mx, my, covered = reprojection_maps(unity, self.oak)
                self.maps = (w, h, mx, my)
                self.get_logger().info(f'Unity camera {w}x{h} -> virtual OAK {self.width}x{self.height}: '
                                       f'{100 * covered:.1f}% of the OAK view is inside the Unity image')
            out = cv2.remap(src, self.maps[2], self.maps[3], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT)
        with self.lock:
            self.view_cache = (frame.seq, out)
            self.stats['view_ms'] += (time.perf_counter() - t0) * 1000
        return out

    def _rgb_job(self, frame):
        import cv2
        bgr = self._view(frame)
        stamp = self._stamp('rgb', frame.capture_mono)
        msgs = []
        if self.compressed_pub is not None:
            ok, enc = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), self.jpeg_quality])
            if not ok:
                raise ValueError('JPEG encode failed')
            m = CompressedImage()
            m.header.stamp, m.header.frame_id = stamp, self.camera_frame_id
            m.format = COMPRESSED_FORMAT
            m.data = byte_array(enc.tobytes())
            msgs.append((self.compressed_pub, m))
        if self.raw_pub is not None and self.raw_pub.get_subscription_count() > 0:
            m = Image()
            m.header.stamp, m.header.frame_id = stamp, self.camera_frame_id
            m.height, m.width = int(bgr.shape[0]), int(bgr.shape[1])
            m.encoding, m.is_bigendian, m.step = RAW_ENCODING, 0, m.width * 3
            m.data = byte_array(bgr.tobytes())
            msgs.append((self.raw_pub, m))
        info = CameraInfo()
        info.header.stamp, info.header.frame_id = stamp, self.camera_frame_id
        info.width, info.height, info.distortion_model = self.camera_info.width, self.camera_info.height, self.camera_info.distortion_model
        info.d, info.k, info.r, info.p = self.camera_info.d, self.camera_info.k, self.camera_info.r, self.camera_info.p
        msgs.append((self.info_pub, info))

        def publish(msgs=msgs):
            for pub, m in msgs:
                pub.publish(m)
        self.delay.at(frame.capture_mono + self.rgb_latency, publish)
        self.stats['rgb'] += 1

    def _nn_job(self, frame):
        bgr = self._view(frame)
        t0 = time.perf_counter()
        prob = self.unet.prob(bgr)                                     # 네트워크 출력 (sigmoid)
        self.stats['nn_ms'] += (time.perf_counter() - t0) * 1000
        thr, low = self.unet.threshold, self.unet.lane_is_low
        mask = ((prob < thr) if low else (prob > thr)).astype(np.uint8) * 255      # camera_node 의 op.lane_mask
        lane = np.clip((1.0 - prob) / max(1e-6, 1.0 - thr), 0.0, 1.0) if low else np.clip(prob / max(1e-6, thr), 0.0, 1.0)
        stamp = self._stamp('nn', frame.capture_mono)
        msgs = []
        for pub, data in ((self.mask_pub, mask), (self.prob_pub, (lane * 255.0 + 0.5).astype(np.uint8))):
            if pub is None:
                continue
            m = Image()
            m.header.stamp, m.header.frame_id = stamp, self.camera_frame_id
            m.height, m.width = int(data.shape[0]), int(data.shape[1])
            m.encoding, m.is_bigendian, m.step = 'mono8', 0, m.width
            m.data = byte_array(np.ascontiguousarray(data).tobytes())
            msgs.append((pub, m))

        def publish(msgs=msgs):
            for pub, m in msgs:
                pub.publish(m)
        self.delay.at(frame.capture_mono + self.nn_latency, publish)
        self.stats['nn'] += 1

    def _report(self):
        with self.lock:
            s, self.stats = self.stats, {k: (0.0 if isinstance(v, float) else 0) for k, v in self.stats.items()}
        period = float(self.get_parameter('status_period_sec').value)
        if not s['frames']:
            return
        d = self.delay.stats_and_reset()
        views = max(1, s['rgb'] + s['nn'])
        self.get_logger().info(
            f'Unity {s["frames"] / period:.1f} fps -> RGB {s["rgb"] / period:.1f} Hz, lane mask {s["nn"] / period:.1f} Hz '
            f'(NN {s["nn_ms"] / max(1, s["nn"]):.1f} ms, view {s["view_ms"] / views:.1f} ms); '
            f'published {d["sent"]}, late {d["late"]} (mean {d["late_mean_ms"]} ms); '
            f'clock ticks without a new Unity frame {s["no_new_frame"]}, worker busy {s["skipped_busy"]}')

    def destroy_node(self):
        self.pool.shutdown(wait=False, cancel_futures=True)
        self.delay.close()
        self.server.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SimOak()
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
