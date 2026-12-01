"""OAK-D Lite conventions recorded on the vehicle (depthai_ros_driver).

IMU (/oak/imu/data, frame oak_imu_frame, 250 Hz on the vehicle): orientation is
always the identity quaternion and every covariance is zero. At rest the
accelerometer reads about (0, -9.9, +0.7) m/s^2, and the controller derives
vehicle yaw rate as -(angular_velocity.y - bias). Correlating the recorded data
with VESC speed and steering gives the mounting axes used here:

  imu x = vehicle left,  imu y = vehicle down,  imu z = vehicle rear

Unity IMU.cs already reports angular velocity and linear acceleration in the
ROS body frame (x forward, y left, z up), without gravity when
GravityCompensation is enabled (the F1TENTH prefab default).

Camera: /oak/rgb/image_raw (bgr8 1280x720), /oak/rgb/image_raw/compressed
(format "bgr8; jpeg compressed bgr8") and /oak/rgb/camera_info share one stamp
and frame oak_rgb_camera_optical_frame.
"""
import struct

import numpy as np

IMU_FRAME_ID = 'oak_imu_frame'
RGB_OPTICAL_FRAME_ID = 'oak_rgb_camera_optical_frame'
COMPRESSED_FORMAT = 'bgr8; jpeg compressed bgr8'
RAW_ENCODING = 'bgr8'
IMAGE_WIDTH = 1280
IMAGE_HEIGHT = 720
GRAVITY = 9.81

# sensor_msgs/CameraInfo values recorded from the vehicle's OAK-D Lite.
CAMERA_INFO = {
    'distortion_model': 'rational_polynomial',
    'd': [-2.7475876808166504, -2.983961820602417, -0.00011217402061447501,
          -0.0001357043656753376, 21.831035614013672, -2.8585548400878906,
          -2.47735857963562, 21.05323600769043],
    'k': [908.9055786132812, 0.0, 619.7097778320312,
          0.0, 908.6591186523438, 368.8159484863281,
          0.0, 0.0, 1.0],
    'r': [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
    'p': [908.9055786132812, 0.0, 619.7097778320312, 0.0,
          0.0, 908.6591186523438, 368.8159484863281, 0.0,
          0.0, 0.0, 1.0, 0.0],
}

# /tf_static recorded from the depthai robot_state_publisher:
# (parent, child, translation xyz, rotation xyzw)
STATIC_TRANSFORMS = [
    ('oak-d-base-frame', 'oak', (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
    ('oak', 'oak_imu_frame', (-0.008, -0.0379, -0.0008), (0.7071068, 0.0, -0.7071068, 0.0)),
    ('oak', 'oak_left_camera_frame', (0.0, 0.0375, 0.0), (0.0, 0.0, 0.0, 1.0)),
    ('oak_left_camera_frame', 'oak_left_camera_optical_frame', (0.0, 0.0, 0.0), (0.5, -0.5, 0.5, -0.5)),
    ('oak', 'oak_model_origin', (0.0, 0.0, 0.0), (0.5, 0.5, 0.5, 0.5)),
    ('oak', 'oak_rgb_camera_frame', (0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)),
    ('oak_rgb_camera_frame', 'oak_rgb_camera_optical_frame', (0.0, 0.0, 0.0), (0.5, -0.5, 0.5, -0.5)),
    ('oak', 'oak_right_camera_frame', (0.0, -0.0375, 0.0), (0.0, 0.0, 0.0, 1.0)),
    ('oak_right_camera_frame', 'oak_right_camera_optical_frame', (0.0, 0.0, 0.0), (0.5, -0.5, 0.5, -0.5)),
]


def body_to_imu(vector):
    """ROS body (x forward, y left, z up) -> recorded oak_imu_frame axes."""
    x, y, z = vector
    return [y, -z, -x]


def imu_sample(angular_velocity_body, linear_acceleration_body, gravity=GRAVITY,
               unity_includes_gravity=False, gyro_bias=(0.0, 0.0, 0.0),
               accel_bias=(0.0, 0.0, 0.0)):
    """Return (angular_velocity, linear_acceleration) in oak_imu_frame."""
    accel = list(linear_acceleration_body)
    if unity_includes_gravity:
        # IMU.cs adds Physics.gravity (0, 0, -g in ROS axes); remove it first.
        accel[2] += gravity
    # A real accelerometer at rest reports +g along the vehicle up axis.
    accel[2] += gravity
    gyro = body_to_imu(angular_velocity_body)
    accel = body_to_imu(accel)
    return ([g + b for g, b in zip(gyro, gyro_bias)],
            [a + b for a, b in zip(accel, accel_bias)])


def jpeg_dimensions(data):
    """Read (width, height) from JPEG SOF markers without decoding."""
    if len(data) < 4 or data[0:2] != b'\xff\xd8':
        raise ValueError('not a JPEG stream')
    pos = 2
    while pos + 4 <= len(data):
        if data[pos] != 0xFF:
            pos += 1
            continue
        marker = data[pos + 1]
        if marker in (0xD8, 0x01) or 0xD0 <= marker <= 0xD7:
            pos += 2
            continue
        if marker == 0xD9:
            break
        if pos + 4 > len(data):
            break
        length = struct.unpack('>H', data[pos + 2:pos + 4])[0]
        if marker in (0xC0, 0xC1, 0xC2, 0xC3, 0xC5, 0xC6, 0xC7, 0xC9, 0xCA, 0xCB, 0xCD, 0xCE, 0xCF):
            if pos + 9 > len(data):
                break
            height, width = struct.unpack('>HH', data[pos + 5:pos + 9])
            return width, height
        pos += 2 + length
    raise ValueError('JPEG SOF marker not found')


def decode_bgr(jpeg):
    import cv2
    image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError('JPEG decode failed')
    return image


def fit_resolution(jpeg, width, height, quality=90):
    """Return (jpeg, bgr or None) matching the recorded resolution."""
    actual = jpeg_dimensions(jpeg)
    if actual == (width, height):
        return jpeg, None
    import cv2
    bgr = cv2.resize(decode_bgr(jpeg), (width, height), interpolation=cv2.INTER_AREA)
    ok, encoded = cv2.imencode('.jpg', bgr, [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
        raise ValueError('JPEG encode failed')
    return encoded.tobytes(), bgr
