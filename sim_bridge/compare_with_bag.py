#!/usr/bin/env python3
"""Compare live simulated topics with the first message of each topic in a recorded bag.

Usage: compare_with_bag.py [bag_dir] [seconds]
Checks message type, frame ids, array lengths and configuration fields (not
data values or stamps), and reports live publish rates. Exit code 1 on mismatch.
"""
import math
import os
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
import rosbag2_py
from rosidl_runtime_py.utilities import get_message

# recorded bags live in ~/project/record/sensor_bags (next to the F1tenth folder) since 2026-11-12
DEFAULT_BAG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'record',
                           'sensor_bags', 'drive30s_20260826_193809')
TOPICS = ['/scan', '/oak/imu/data', '/oak/rgb/camera_info', '/oak/rgb/image_raw/compressed',
          '/sensors/core', '/joy']


def first_messages(bag_dir):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    found = {}
    while reader.has_next() and len(found) < len([t for t in TOPICS if t in types]):
        topic, raw, _ = reader.read_next()
        if topic in TOPICS and topic not in found:
            found[topic] = deserialize_message(raw, get_message(types[topic]))
    return types, found


def describe(msg):
    """Configuration view of a message: everything except stamps and bulk data."""
    name = type(msg).__name__
    d = {'type': name}
    if hasattr(msg, 'header'):
        d['frame_id'] = msg.header.frame_id
    if name == 'LaserScan':
        d.update(n_ranges=len(msg.ranges), n_intensities=len(msg.intensities),
                 angle_min=round(msg.angle_min, 6), angle_max=round(msg.angle_max, 6),
                 angle_increment=round(msg.angle_increment, 8),
                 range_min=round(msg.range_min, 4), range_max=round(msg.range_max, 2),
                 inf_fraction=round(sum(1 for r in msg.ranges if math.isinf(r)) / max(1, len(msg.ranges)), 2),
                 scan_time=round(msg.scan_time, 4))
    elif name == 'Imu':
        q = msg.orientation
        d.update(orientation=(q.x, q.y, q.z, q.w),
                 orientation_cov=list(msg.orientation_covariance),
                 angular_velocity_cov=list(msg.angular_velocity_covariance),
                 linear_acceleration_cov=list(msg.linear_acceleration_covariance),
                 accel=[round(v, 2) for v in (msg.linear_acceleration.x, msg.linear_acceleration.y,
                                              msg.linear_acceleration.z)])
    elif name == 'CameraInfo':
        d.update(width=msg.width, height=msg.height, distortion_model=msg.distortion_model,
                 d=[round(v, 6) for v in msg.d], k=[round(v, 4) for v in msg.k],
                 r=list(msg.r), p=[round(v, 4) for v in msg.p],
                 binning=(msg.binning_x, msg.binning_y))
    elif name == 'CompressedImage':
        d.update(format=msg.format, jpeg_magic=bytes(msg.data[:2]) == b'\xff\xd8')
    elif name == 'VescStateStamped':
        s = msg.state
        d.update(fields=sorted(k for k in s.get_fields_and_field_types()),
                 controller_id=s.controller_id, fault_code=s.fault_code,
                 voltage_input=round(s.voltage_input, 1))
    elif name == 'Joy':
        d.update(n_axes=len(msg.axes), n_buttons=len(msg.buttons),
                 axes_4_5=(msg.axes[4], msg.axes[5]) if len(msg.axes) > 5 else None)
    return d


COMPARE_KEYS = {
    'LaserScan': ['type', 'frame_id', 'n_ranges', 'n_intensities', 'angle_min', 'angle_max',
                  'angle_increment', 'range_min', 'range_max'],
    'Imu': ['type', 'frame_id', 'orientation', 'orientation_cov', 'angular_velocity_cov',
            'linear_acceleration_cov'],
    'CameraInfo': ['type', 'frame_id', 'width', 'height', 'distortion_model', 'd', 'k', 'r', 'p', 'binning'],
    'CompressedImage': ['type', 'frame_id', 'format', 'jpeg_magic'],
    'VescStateStamped': ['type', 'frame_id', 'fields', 'controller_id', 'fault_code', 'voltage_input'],
    'Joy': ['type', 'frame_id', 'n_axes', 'n_buttons', 'axes_4_5'],
}


def main():
    bag_dir = sys.argv[1] if len(sys.argv) > 1 else DEFAULT_BAG
    seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
    types, recorded = first_messages(bag_dir)
    rclpy.init()
    node = Node('compare_with_bag')
    live = {t: [] for t in TOPICS}
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=50,
                     reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
    for topic in TOPICS:
        if topic in types:
            node.create_subscription(get_message(types[topic]), topic,
                                     (lambda t: lambda m: live[t].append((time.monotonic(), m)))(topic), qos)
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.try_shutdown()

    mismatches = 0
    print(f'bag: {bag_dir}\nlistened {seconds:g} s on ROS_DOMAIN_ID={os.environ.get("ROS_DOMAIN_ID", "0")}\n')
    for topic in TOPICS:
        if topic not in recorded:
            print(f'{topic}: not in bag, skipped')
            continue
        ref = describe(recorded[topic])
        msgs = live[topic]
        if not msgs:
            print(f'{topic}: recorded {ref["type"]}; LIVE: NO MESSAGES in {seconds:g} s  <-- missing')
            mismatches += 1
            continue
        stamps = [t for t, _ in msgs]
        rate = (len(stamps) - 1) / (stamps[-1] - stamps[0]) if len(stamps) > 1 else 0.0
        cur = describe(msgs[-1][1])
        diffs = [k for k in COMPARE_KEYS[ref['type']] if ref.get(k) != cur.get(k)]
        status = 'OK' if not diffs else 'MISMATCH'
        mismatches += bool(diffs)
        print(f'{topic}: {status}; live {len(msgs)} msgs, {rate:.1f} Hz')
        for k in COMPARE_KEYS[ref['type']]:
            mark = '  ' if k not in diffs else '!!'
            print(f'   {mark} {k:22s} bag={ref.get(k)!r}  live={cur.get(k)!r}')
        for k in ('inf_fraction', 'scan_time', 'accel'):
            if k in cur:
                print(f'      {k:22s} bag={ref.get(k)!r}  live={cur.get(k)!r}  (data, not compared)')
    print('\nRESULT:', 'all recorded layouts matched' if not mismatches else f'{mismatches} topic(s) differ or are missing')
    sys.exit(1 if mismatches else 0)


if __name__ == '__main__':
    main()
