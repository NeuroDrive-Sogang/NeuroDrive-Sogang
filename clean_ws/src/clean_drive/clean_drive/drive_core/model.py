"""A driving model as files, and one decision of it (no ROS).

    models/<name>/spec.yaml     what the model was trained on: picture, LiDAR bins, scales, guard numbers
                  policy.onnx   picture + LiDAR + speed + memory -> steering, speed, memory   (one step)
                  guard.onnx    top of the picture -> probability of a red light
                  check.npz     recorded inputs with the answers the PC gave (tools/drive_bench.py compares)
    made by tools/model_export from the training results; run here with ONNX Runtime.

    model = load(folder, providers=['CPUExecutionProvider'], threads=1, jpeg_as_trained=True)
    model.reset()                                  # empty memory: whenever driving (re)starts
    d = model.step(frame_bgr, ranges_m, speed_mps) # -> Decision

The policy keeps a memory (GRU state, 128 numbers) from step to step; it was trained on 10 steps per second.
The guard is separate from the policy: "red" from the 3rd picture in a row with probability above its threshold.
"""
import os
import time
from typing import NamedTuple

import numpy as np
import yaml

from .inputs import Lidar, Picture, speed as speed_input


class Decision(NamedTuple):
    steering_rad: float        # wheel angle, left positive
    speed_mps: float           # what the policy wants (the guard does not change it: see `stop`)
    stop: bool                 # the guard sees a red light
    red_probability: float
    picture_ms: float          # time the three parts took
    policy_ms: float
    guard_ms: float


def read_spec(folder):
    with open(os.path.join(folder, 'spec.yaml'), encoding='utf-8') as f:
        spec = yaml.safe_load(f)
    for key in ('name', 'picture', 'lidar', 'speed_scale_mps', 'steering_scale_rad', 'memory', 'policy', 'guard'):
        if key not in spec:
            raise ValueError(f'{folder}/spec.yaml has no "{key}"')
    return spec


def session(path, providers, threads=1, tensorrt_fp16=True):
    """One ONNX Runtime session. providers: tried in this order, each must exist in the installed build
    (tools/install_pydeps.sh --check lists them). The CPU provider works everywhere; CUDA and TensorRT need
    NVIDIA's Jetson build. A TensorRT engine is built at the first start (minutes) and kept next to the model."""
    import onnxruntime as ort
    missing = [p for p in providers if p not in ort.get_available_providers()]
    if missing:
        raise RuntimeError(f'this ONNX Runtime has no {", ".join(missing)} (it has: {", ".join(ort.get_available_providers())})')
    options = ort.SessionOptions()
    options.intra_op_num_threads = int(threads)
    options.inter_op_num_threads = 1
    options.log_severity_level = 3
    # worker threads sleep between two decisions instead of spinning through the 90 ms pause (only matters for threads > 1)
    options.add_session_config_entry('session.intra_op.allow_spinning', '0')
    wanted = []
    for name in providers:
        if name == 'TensorrtExecutionProvider':
            cache = os.path.join(os.path.dirname(path), 'trt_cache')
            os.makedirs(cache, exist_ok=True)
            wanted.append((name, {'trt_fp16_enable': bool(tensorrt_fp16), 'trt_engine_cache_enable': True,
                                  'trt_engine_cache_path': cache}))
        else:
            wanted.append(name)
    return ort.InferenceSession(str(path), sess_options=options, providers=wanted)


class Guard:
    """Traffic-light guard. The crop and the 160x64 resize are made with PIL's bilinear filter, as both trainings
    made them (another resize filter gives the classifier pictures it has not seen)."""

    def __init__(self, run, spec):
        from PIL import Image
        self._image = Image
        self._run = run
        self.crop, self.size = float(spec['crop_top_ratio']), (int(spec['width']), int(spec['height']))
        self.threshold, self.stop_frames = float(spec['threshold']), int(spec['stop_frames'])
        self._tensor = np.empty((1, 3, self.size[1], self.size[0]), np.float32)
        self.streak = 0

    def reset(self):
        self.streak = 0

    def step(self, rgb):
        top = rgb[:max(1, int(rgb.shape[0] * self.crop))]
        small = np.asarray(self._image.fromarray(top).resize(self.size, self._image.BILINEAR))
        np.multiply(small.transpose(2, 0, 1), np.float32(1.0 / 255.0), out=self._tensor[0])
        probability = float(self._run(self._tensor))
        self.streak = min(self.stop_frames, self.streak + 1) if probability > self.threshold else 0
        return probability, self.streak >= self.stop_frames


class Model:
    def __init__(self, folder, spec, policy_session, guard_session, jpeg_as_trained=False):
        self.folder, self.spec, self.name = folder, spec, str(spec['name'])
        picture, lidar = spec['picture'], spec['lidar']
        self.picture = Picture(picture['width'], picture['height'], picture['mean'], picture['std'],
                               jpeg_quality=int(picture.get('jpeg_quality', 0)) if jpeg_as_trained else 0)
        self.lidar = Lidar(lidar['bins'], lidar['max_range_m'], lidar['rule'])
        self.speed_scale, self.steering_scale = float(spec['speed_scale_mps']), float(spec['steering_scale_rad'])
        self.rate_hz = float(spec.get('decisions_per_second', 10))
        self._policy = policy_session
        self._guard_session = guard_session
        self.guard = Guard(lambda top: guard_session.run(['stop_probability'], {'fpv_top': top})[0].reshape(-1)[0], spec['guard'])
        self._empty = np.zeros((1, 1, int(spec['memory'])), np.float32)
        self.memory = self._empty
        self.rgb = None
        import onnxruntime as ort
        threads = policy_session.get_session_options().intra_op_num_threads
        self.backend = f'onnxruntime {ort.__version__} {policy_session.get_providers()[0]} x{threads}'

    def reset(self):
        """Empty memory and no red-light streak: every drive starts like this (as in training and in the test drives)."""
        self.memory = self._empty
        self.guard.reset()

    def step(self, frame_bgr, ranges_m, measured_speed_mps):
        a = time.perf_counter()
        rgb = self.rgb = self.picture.rgb(frame_bgr)             # kept for record.py: the picture of this step
        feed = {'fpv': self.picture.tensor(rgb), 'lidar': self.lidar.tensor(ranges_m),
                'current_speed': speed_input(measured_speed_mps, self.speed_scale), 'h_prev': self.memory}
        b = time.perf_counter()
        steering, target, self.memory = self._policy.run(['steering', 'target_speed', 'h_next'], feed)
        c = time.perf_counter()
        probability, stop = self.guard.step(rgb)
        d = time.perf_counter()
        return Decision(float(steering.reshape(-1)[0]) * self.steering_scale, float(target.reshape(-1)[0]) * self.speed_scale,
                        stop, probability, (b - a) * 1e3, (c - b) * 1e3, (d - c) * 1e3)

    def warm_up(self, times=5):
        """The first runs of a session are slow (memory, kernels, a TensorRT engine). Makes them on a grey picture
        and returns what one step takes afterwards [ms]. Memory and guard are empty again when it returns."""
        width, height = self.picture.size
        frame = np.full((height, width, 3), 128, np.uint8)
        ranges = np.full(max(self.lidar.bins, 2160), np.inf, np.float32)
        took = []
        for _ in range(times):
            start = time.perf_counter()
            self.step(frame, ranges, 0.0)
            took.append((time.perf_counter() - start) * 1e3)
        self.reset()
        return float(np.median(took[-3:]))


def load(folder, providers=('CPUExecutionProvider',), threads=1, tensorrt_fp16=True, jpeg_as_trained=False):
    """jpeg_as_trained: pass camera frames through JPEG as the training pictures were (spec picture.jpeg_quality).
    True for frames straight from a camera (drive_core); False for pictures that already are training samples
    (check.npz, the export's comparison)."""
    folder = os.path.abspath(os.path.expanduser(str(folder)))
    spec = read_spec(folder)
    policy = session(os.path.join(folder, spec['policy']), list(providers), threads, tensorrt_fp16)
    guard = session(os.path.join(folder, spec['guard']['file']), list(providers), 1, tensorrt_fp16)   # a small network: one thread
    return Model(folder, spec, policy, guard, jpeg_as_trained)
