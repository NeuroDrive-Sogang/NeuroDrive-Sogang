"""Parse the Unity wire fields and retain the original joystick layout."""
from dataclasses import dataclass
import math

# Verified in the original recorded /joy: 8 axes, 24 buttons; triggers at rest +1.
NEUTRAL_AXES = (0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 0.0, 0.0)
NEUTRAL_BUTTONS = (0,) * 24


@dataclass(frozen=True)
class InputState:
    axes: tuple
    buttons: tuple
    active: bool
    received_monotonic: float


def values(value):
    if isinstance(value, str):
        return value.split()
    if isinstance(value, list):
        return value
    raise ValueError('expected a space-separated string or array')


def load_intervals(path, topic):
    """Publish intervals recorded on the real car (sim_bridge/bag_timing.py JSON).

    A bare file name is looked up in f1tenth_sim_sensors/share/config, where the
    recorded timing files are installed.
    """
    import json
    from pathlib import Path
    resolved = Path(str(path)).expanduser()
    if not resolved.is_absolute() and not resolved.exists():
        try:
            from ament_index_python.packages import get_package_share_directory
            share = Path(get_package_share_directory('f1tenth_sim_sensors')) / 'config' / resolved
            if share.exists():
                resolved = share
        except Exception:  # noqa: BLE001 - outside a sourced workspace
            pass
    with open(resolved, encoding='utf-8') as handle:
        data = json.load(handle)
    try:
        intervals = [float(v) for v in data['topics'][topic]['intervals_sec']]
    except (KeyError, TypeError, ValueError):
        raise ValueError(f'{resolved} has no intervals for {topic}') from None
    if not intervals or not all(math.isfinite(v) and v > 0 for v in intervals):
        raise ValueError('intervals must be positive and finite')
    return intervals


def parse_packet(packet, vehicle_id):
    if not isinstance(packet, dict):
        raise ValueError('expected a JSON object')
    if packet.get('vehicle_id') != vehicle_id:
        return None
    active = packet.get('active') in (True, 1, '1', 'true', 'True')
    received = float(packet['received_monotonic'])
    if not math.isfinite(received):
        raise ValueError('invalid arrival timestamp')
    if not active:
        return InputState(NEUTRAL_AXES, NEUTRAL_BUTTONS, False, received)
    raw_axes = [float(v) for v in values(packet.get('axes'))]
    raw_buttons = [float(v) for v in values(packet.get('buttons'))]
    if not 3 <= len(raw_axes) <= 8 or not 10 <= len(raw_buttons) <= 24:
        raise ValueError('expected 3..8 axes and 10..24 buttons')
    if not all(math.isfinite(v) and -1.0 <= v <= 1.0 for v in raw_axes):
        raise ValueError('axes must be finite and in [-1, 1]')
    if not all(v in (0.0, 1.0) for v in raw_buttons):
        raise ValueError('buttons must be 0 or 1')
    axes, buttons = list(NEUTRAL_AXES), list(NEUTRAL_BUTTONS)
    axes[:len(raw_axes)] = raw_axes
    buttons[:len(raw_buttons)] = [int(v) for v in raw_buttons]
    return InputState(tuple(axes), tuple(buttons), True, received)


def effective_input(state, now, timeout):
    if state is None:
        return NEUTRAL_AXES, NEUTRAL_BUTTONS, 'waiting'
    age = now - state.received_monotonic
    if age < -0.1 or age > timeout:
        return NEUTRAL_AXES, NEUTRAL_BUTTONS, 'stale'
    if not state.active:
        return NEUTRAL_AXES, NEUTRAL_BUTTONS, 'inactive'
    return state.axes, state.buttons, 'active'
