#!/usr/bin/env python3
"""Extract the publish intervals of a recorded bag so the simulated nodes can replay them.

    python3 sim_bridge/bag_timing.py ../record/sensor_bags/drive30s_20260826_193809 \
        f1tenth_ws/src/f1tenth_sim_sensors/config/bag_intervals_drive30s_193809.json

Writes {"bag": ..., "duration_sec": ..., "topics": {topic: {"count", "rate_hz",
"median_ms", "p95_ms", "max_ms", "intervals_sec": [...]}}} using the bag's receive
timestamps (the moment the recorder got each message on the car).
Without an output path it only prints the per-topic summary.
"""
import json
import os
import sys

import numpy as np
import rosbag2_py

TOPICS = ['/scan', '/oak/rgb/image_raw/compressed', '/oak/rgb/image_raw', '/oak/imu/data',
          '/sensors/core', '/joy', '/commands/servo/position', '/commands/motor/duty_cycle']


def read_intervals(bag_dir):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    times = {}
    while reader.has_next():
        topic, _, t = reader.read_next()
        if topic in TOPICS:
            times.setdefault(topic, []).append(t * 1e-9)
    out, duration = {}, 0.0
    for topic, stamps in times.items():
        t = np.array(stamps)
        if len(t) < 3:
            continue
        d = np.diff(t)
        duration = max(duration, float(t[-1] - t[0]))
        out[topic] = {'count': int(len(t)), 'rate_hz': round(float(len(t) / (t[-1] - t[0])), 2),
                      'median_ms': round(float(np.median(d) * 1000), 2),
                      'p95_ms': round(float(np.percentile(d, 95) * 1000), 2),
                      'max_ms': round(float(d.max() * 1000), 2),
                      'intervals_sec': [round(float(v), 5) for v in d]}
    return {'bag': os.path.basename(os.path.normpath(bag_dir)), 'duration_sec': round(duration, 3), 'topics': out}


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    data = read_intervals(sys.argv[1])
    print(f'bag {data["bag"]}  {data["duration_sec"]} s')
    for topic, info in sorted(data['topics'].items()):
        print(f'{topic:34s} n={info["count"]:5d} {info["rate_hz"]:6.1f} Hz  interval ms: '
              f'median {info["median_ms"]:6.1f}  p95 {info["p95_ms"]:6.1f}  max {info["max_ms"]:7.1f}')
    if len(sys.argv) > 2:
        with open(sys.argv[2], 'w', encoding='utf-8') as f:
            json.dump(data, f, separators=(',', ':'))
            f.write('\n')
        print('written', sys.argv[2])
    return 0


if __name__ == '__main__':
    sys.exit(main())
