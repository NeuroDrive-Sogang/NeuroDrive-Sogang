"""Helpers shared by the simulated sensor nodes."""
import heapq
import json
import math
from pathlib import Path
import threading
import time


def parse_vector(value, count=None):
    """Unity sends vectors as space separated strings; accept arrays as well."""
    if isinstance(value, str):
        parts = value.split()
    elif isinstance(value, (list, tuple)):
        parts = list(value)
    else:
        raise ValueError('expected a space-separated string or array')
    result = [float(v) for v in parts]
    if not all(math.isfinite(v) for v in result):
        raise ValueError('vector contains non-finite values')
    if count is not None and len(result) != count:
        raise ValueError('expected %d values, got %d' % (count, len(result)))
    return result


def packet_for_vehicle(packet, vehicle_id):
    """Return the packet if it is a JSON object for this vehicle, else None."""
    if not isinstance(packet, dict):
        raise ValueError('expected a JSON object')
    if packet.get('vehicle_id') != vehicle_id:
        return None
    received = float(packet['received_monotonic'])
    if not math.isfinite(received):
        raise ValueError('invalid arrival timestamp')
    return packet


class RateLimitedLog:
    """Log the same kind of problem at most once per interval."""

    def __init__(self, logger, interval=5.0):
        self._logger = logger
        self._interval = interval
        self._last = {}

    def warn(self, key, message):
        now = time.monotonic()
        if now - self._last.get(key, -math.inf) >= self._interval:
            self._logger.warning(message)
            self._last[key] = now


def resolve_config_path(path):
    """A bare file name refers to f1tenth_sim_sensors/share/config (installed copy)."""
    candidate = Path(str(path)).expanduser()
    if candidate.is_absolute() or candidate.exists():
        return candidate
    try:
        from ament_index_python.packages import get_package_share_directory
        share = Path(get_package_share_directory('f1tenth_sim_sensors')) / 'config' / candidate
        if share.exists():
            return share
    except Exception:  # noqa: BLE001 - no ament index outside a sourced workspace
        pass
    return candidate


class IntervalReplay:
    """Cycle through the publish intervals recorded on the real car.

    The file is written by sim_bridge/bag_timing.py from a rosbag; replaying its
    intervals (for example /sensors/core arriving at 5-7 Hz with pauses up to 1 s)
    reproduces the real driver timing that a controller must tolerate.
    """

    def __init__(self, intervals, source=''):
        values = [float(v) for v in intervals]
        if not values or not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError('intervals must be positive and finite')
        self.intervals = values
        self.source = source
        self.index = 0

    @classmethod
    def load(cls, path, topic):
        resolved = resolve_config_path(path)
        with open(resolved, encoding='utf-8') as handle:
            data = json.load(handle)
        try:
            intervals = data['topics'][topic]['intervals_sec']
        except (KeyError, TypeError):
            raise ValueError(f'{resolved} has no intervals for {topic}') from None
        return cls(intervals, f'{data.get("bag", resolved.name)} {topic}')

    def next(self):
        value = self.intervals[self.index]
        self.index = (self.index + 1) % len(self.intervals)
        return value

    def summary(self):
        ordered = sorted(self.intervals)
        count = len(ordered)
        return (f'{count} recorded intervals ({self.source}): {count / sum(ordered):.1f} Hz mean, '
                f'median {ordered[count // 2] * 1000:.1f} ms, max {ordered[-1] * 1000:.0f} ms')


class DelayLine:
    """Run callables at given time.monotonic() instants from one background thread.

    Used to give simulated messages the latency of the real sensor: a message is
    stamped with the (estimated) Unity capture time and published `latency` later,
    as the real driver does (e.g. /scan arrives 33.6 ms after its stamp on the car).
    rclpy publishers may be used from this thread.
    """

    def __init__(self, name='delay-line', late_tolerance_sec=0.005):
        self._heap = []
        self._cv = threading.Condition()
        self._seq = 0
        self._stop = False
        self.tolerance = float(late_tolerance_sec)
        self.sent = self.late = 0
        self.late_sum = 0.0
        self.errors = 0
        self._thread = threading.Thread(target=self._run, name=name, daemon=True)
        self._thread.start()

    def at(self, when, fn):
        with self._cv:
            heapq.heappush(self._heap, (float(when), self._seq, fn))
            self._seq += 1
            self._cv.notify()

    def pending(self):
        with self._cv:
            return len(self._heap)

    def _run(self):
        while True:
            with self._cv:
                while not self._stop:
                    if self._heap:
                        wait = self._heap[0][0] - time.monotonic()
                        if wait <= 0:
                            break
                        self._cv.wait(wait)
                    else:
                        self._cv.wait()
                if self._stop:
                    return
                when, _, fn = heapq.heappop(self._heap)
            lateness = time.monotonic() - when
            self.sent += 1
            if lateness > self.tolerance:
                self.late += 1
                self.late_sum += lateness
            try:
                fn()
            except Exception:  # noqa: BLE001 - a failed publish (shutdown) must not stop the line
                self.errors += 1

    def stats_and_reset(self):
        out = dict(sent=self.sent, late=self.late,
                   late_mean_ms=round(1000.0 * self.late_sum / self.late, 1) if self.late else 0.0)
        self.sent = self.late = 0
        self.late_sum = 0.0
        return out

    def close(self):
        with self._cv:
            self._stop = True
            self._cv.notify()
        self._thread.join(timeout=1.0)


def ros_time_ns(clock, mono):
    """ROS time (ns) of a time.monotonic() instant in the past or future."""
    return clock.now().nanoseconds - int(round((time.monotonic() - float(mono)) * 1e9))


def recorded_qos():
    """QoS seen on every recorded sensor topic: reliable, volatile, keep last 10."""
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.VOLATILE)
