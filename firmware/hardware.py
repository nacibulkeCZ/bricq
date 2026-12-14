"""Single source of truth for hardware wiring and the ServoBus abstraction.

Modes (see modes/) import LEGS and ServoBus from here. Add a new leg's channels
once wired — all downstream code picks it up without changes.

The real `AdafruitServoBus` imports only when adafruit-circuitpython-servokit is
installed (the Pi). On a dev machine the import fails silently and `default_bus()`
returns a `FakeServoBus` — safe to run routes without hardware.

LEGS and STAND_POSE values below are first-run defaults. If a calibration file
exists at CONFIG_PATH (outside the release dir, so it survives `bricq update`),
its contents override these defaults at import time. Writes go through
`write_stand_pose`, `write_leg_offsets`, and the other calibration writers."""
import json
import os
from pathlib import Path


CONFIG_PATH = Path(os.environ.get(
    'BRICQ_CALIBRATION_FILE',
    Path.home() / '.local/share/bricq/calibration.json',
))


LEGS = {
    'front-left':  {'knee': 11, 'thigh': 15},
    'back-left':   {'knee': 6,  'thigh': 0},
    'front-right': {'knee': 13, 'thigh': 9},
    'back-right':  {'knee': 4,  'thigh': 2},
}

# Left-side servos face the opposite direction from the right, so the same
# commanded body angle needs an inverted servo command on the left.
LEG_SIGNS = {
    'front-left':  -1,
    'back-left':   -1,
    'front-right': +1,
    'back-right':  +1,
}

# Whole-body crouch that holds the robot stably on four feet. Tuned live in
# `bricq stand`. Walk-style modes should oscillate around this pose, not zero.
STAND_POSE = {'thigh': 27, 'knee': 15}

# Per-leg body-frame offset added on top of STAND_POSE before sign-flip.
# Compensates for residual mechanical asymmetry once SERVO_TRIMS has pinned
# each servo's zero: even with perfect zeros, leg-length and linkage variations
# mean one chosen STAND_POSE won't land all four feet at the same height.
# Same sign convention for left and right — operator doesn't mentally flip.
# Tune and save live in `bricq stand`.
LEG_OFFSET_RANGE = (-20, 20)
LEG_OFFSETS = {
    'front-left':  {'thigh': 0, 'knee': 0},
    'front-right': {'thigh': 0, 'knee': 0},
    'back-left':   {'thigh': 0, 'knee': 0},
    'back-right':  {'thigh': 0, 'knee': 0},
}

# Per-channel calibration offset in degrees, applied inside ServoBus.set_angle.
# Compensates for however the servo horn landed when you screwed it in: a
# commanded 0° reaches the same physical joint position across all 8 servos.
# Tune live in `bricq calibrate`.
SERVO_TRIMS = {0: 6, 2: 0, 4: 16, 6: 11, 9: -11, 11: -19, 13: -6, 15: -10}

ANGLE_RANGE = (-90, 90)
PULSE_WIDTH_RANGE = (500, 2500)

# Controller mode tuning. Persisted alongside stand-pose calibration so the
# operator's phone-tuned settings survive `bricq update`.
CONTROLLER_SETTINGS = {
    'stride_max_mm': 90.0,
    'speed': 1.5,
    'lift_mm': 20.0,
    'spot_scale': 1.0,
    'stride_scale': {
        'front-left': 1.0,
        'front-right': 1.0,
        'back-left': 1.0,
        'back-right': 1.0,
    },
}


class ServoBus:
    def set_angle(self, channel, angle):
        raise NotImplementedError

    def release(self, channel):
        raise NotImplementedError


def _trimmed(channel, angle):
    """Apply per-channel trim and clamp to the servo's commandable range."""
    lo, hi = ANGLE_RANGE
    return max(lo, min(hi, angle + SERVO_TRIMS.get(channel, 0)))


class FakeServoBus(ServoBus):
    def __init__(self):
        self.calls = []
        self.positions = {}

    def set_angle(self, channel, angle):
        trimmed = _trimmed(channel, angle)
        self.calls.append(('set', channel, trimmed))
        self.positions[channel] = trimmed

    def release(self, channel):
        self.calls.append(('release', channel))
        self.positions[channel] = None


try:
    from adafruit_servokit import ServoKit  # type: ignore

    class AdafruitServoBus(ServoBus):
        def __init__(self):
            self._kit = ServoKit(channels=16)
            for channel in _wired_channels():
                self._kit.servo[channel].set_pulse_width_range(*PULSE_WIDTH_RANGE)
                self._kit.servo[channel].angle = None

        def set_angle(self, channel, angle):
            self._kit.servo[channel].angle = 90 + _trimmed(channel, angle)

        def release(self, channel):
            self._kit.servo[channel].angle = None
except ImportError:
    AdafruitServoBus = None


def _wired_channels():
    return {ch for leg in LEGS.values() for ch in leg.values() if isinstance(ch, int)}


def default_bus():
    if AdafruitServoBus is None:
        return FakeServoBus()
    return AdafruitServoBus()


def resolve_leg(name):
    if name not in LEGS:
        raise ValueError('Unknown leg: ' + name + '. Available: ' + ', '.join(LEGS))
    channels = LEGS[name]
    if not all(isinstance(ch, int) for ch in channels.values()):
        raise ValueError('Leg ' + name + ' is not wired yet.')
    return dict(channels)


def stand_pose_for(leg_name):
    """Body-frame STAND_POSE plus this leg's per-leg offset. Pre sign-flip."""
    offset = LEG_OFFSETS.get(leg_name, {})
    return {
        'thigh': STAND_POSE['thigh'] + offset.get('thigh', 0),
        'knee':  STAND_POSE['knee']  + offset.get('knee',  0),
    }


def _load_config():
    """Return the calibration JSON dict, or {} if the file is missing/empty."""
    try:
        with CONFIG_PATH.open('r', encoding='utf-8') as config_file:
            data = json.load(config_file)
    except (FileNotFoundError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def _save_config(config):
    """Atomically replace the calibration file with `config` (dict)."""
    CONFIG_PATH.parent.mkdir(parents=True, exist_ok=True)
    tmp = CONFIG_PATH.with_name(CONFIG_PATH.name + '.tmp')
    with tmp.open('w', encoding='utf-8') as config_file:
        json.dump(config, config_file, indent=2, sort_keys=True)
        config_file.write('\n')
    os.replace(tmp, CONFIG_PATH)


def _apply_config():
    """Override LEGS, LEG_SIGNS, and STAND_POSE from the calibration file (if any)."""
    config = _load_config()
    stand_pose = config.get('stand_pose')
    if isinstance(stand_pose, dict):
        for key in ('thigh', 'knee'):
            if isinstance(stand_pose.get(key), int):
                STAND_POSE[key] = stand_pose[key]
    legs = config.get('legs')
    if isinstance(legs, dict):
        for name, channels in legs.items():
            if name in LEGS and isinstance(channels, dict):
                for joint in ('thigh', 'knee'):
                    if isinstance(channels.get(joint), int):
                        LEGS[name][joint] = channels[joint]
    leg_signs = config.get('leg_signs')
    if isinstance(leg_signs, dict):
        for name, sign in leg_signs.items():
            if name in LEG_SIGNS and sign in (-1, 1):
                LEG_SIGNS[name] = sign
    servo_trims = config.get('servo_trims')
    if isinstance(servo_trims, dict):
        # JSON keys are strings; SERVO_TRIMS is keyed by int channel number.
        for channel_key, trim in servo_trims.items():
            try:
                channel = int(channel_key)
            except (TypeError, ValueError):
                continue
            if channel in SERVO_TRIMS and isinstance(trim, int):
                SERVO_TRIMS[channel] = trim
    offsets = config.get('leg_offsets')
    if isinstance(offsets, dict):
        for leg, joints in offsets.items():
            if leg in LEG_OFFSETS and isinstance(joints, dict):
                for joint in ('thigh', 'knee'):
                    value = joints.get(joint)
                    if type(value) is int and LEG_OFFSET_RANGE[0] <= value <= LEG_OFFSET_RANGE[1]:
                        LEG_OFFSETS[leg][joint] = value
    settings = config.get('controller_settings')
    if isinstance(settings, dict):
        for key in ('stride_max_mm', 'speed', 'lift_mm', 'spot_scale'):
            value = settings.get(key)
            if isinstance(value, (int, float)) and not isinstance(value, bool):
                CONTROLLER_SETTINGS[key] = float(value)
        scale = settings.get('stride_scale')
        if isinstance(scale, dict):
            for leg, value in scale.items():
                if (leg in CONTROLLER_SETTINGS['stride_scale']
                        and isinstance(value, (int, float)) and not isinstance(value, bool)):
                    CONTROLLER_SETTINGS['stride_scale'][leg] = float(value)


def write_controller_settings(updates):
    """Merge partial controller settings into calibration.json atomically."""
    if not isinstance(updates, dict):
        raise ValueError('controller settings must be an object')
    merged = {
        'stride_max_mm': CONTROLLER_SETTINGS['stride_max_mm'],
        'speed':          CONTROLLER_SETTINGS['speed'],
        'lift_mm':        CONTROLLER_SETTINGS['lift_mm'],
        'spot_scale':     CONTROLLER_SETTINGS['spot_scale'],
        'stride_scale': dict(CONTROLLER_SETTINGS['stride_scale']),
    }
    for key in ('stride_max_mm', 'speed', 'lift_mm', 'spot_scale'):
        if key in updates:
            value = updates[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                raise ValueError('%s must be a number' % key)
            merged[key] = float(value)
    if 'stride_scale' in updates:
        value = updates['stride_scale']
        if not isinstance(value, dict):
            raise ValueError('stride_scale must be an object')
        for leg, v in value.items():
            if leg not in merged['stride_scale']:
                raise ValueError('unknown leg: %r' % leg)
            if isinstance(v, bool) or not isinstance(v, (int, float)):
                raise ValueError('stride_scale[%s] must be a number' % leg)
            merged['stride_scale'][leg] = float(v)
    config = _load_config()
    config['controller_settings'] = merged
    _save_config(config)
    for key in ('stride_max_mm', 'speed', 'lift_mm', 'spot_scale'):
        CONTROLLER_SETTINGS[key] = merged[key]
    CONTROLLER_SETTINGS['stride_scale'].update(merged['stride_scale'])


def write_leg_offsets(offsets):
    """Persist body-frame leveling offsets, preserving other calibration."""
    snapshot = {leg: dict(joints) for leg, joints in LEG_OFFSETS.items()}
    for leg, joints in offsets.items():
        if leg not in snapshot or not isinstance(joints, dict):
            raise ValueError('Unknown leg or invalid offsets')
        for joint, value in joints.items():
            if (joint not in ('thigh', 'knee') or type(value) is not int
                    or not LEG_OFFSET_RANGE[0] <= value <= LEG_OFFSET_RANGE[1]):
                raise ValueError('Invalid leg offset')
            snapshot[leg][joint] = value
    config = _load_config()
    config['leg_offsets'] = snapshot
    _save_config(config)
    for leg, joints in snapshot.items():
        LEG_OFFSETS[leg].update(joints)


def write_stand_pose(pose):
    """Persist STAND_POSE to CONFIG_PATH so it survives `bricq update`."""
    thigh = int(pose['thigh'])
    knee = int(pose['knee'])
    config = _load_config()
    config['stand_pose'] = {'thigh': thigh, 'knee': knee}
    _save_config(config)
    STAND_POSE['thigh'] = thigh
    STAND_POSE['knee'] = knee


def write_wiring(legs, signs):
    """Save the complete channel/direction mapping in one atomic replacement."""
    if set(legs) != set(LEGS) or set(signs) != set(LEG_SIGNS):
        raise ValueError('Wiring must include every leg')
    snapshot = {}
    channels_seen = set()
    for name, joints in legs.items():
        if not isinstance(joints, dict) or set(joints) != {'thigh', 'knee'}:
            raise ValueError('Each leg needs thigh and knee channels')
        snapshot[name] = dict(joints)
        for channel in joints.values():
            if type(channel) is not int or not 0 <= channel <= 15 or channel in channels_seen:
                raise ValueError('Channels must be unique integers from 0 to 15')
            channels_seen.add(channel)
    if any(type(sign) is not int or sign not in (-1, 1) for sign in signs.values()):
        raise ValueError('Leg signs must be -1 or +1')
    config = _load_config()
    config.update(legs=snapshot, leg_signs=dict(signs))
    _save_config(config)
    for name, joints in snapshot.items():
        LEGS[name].update(joints)
    LEG_SIGNS.update(signs)


def write_legs(legs):
    """Persist channel assignment to CONFIG_PATH so it survives `bricq update`."""
    snapshot = {name: {joint: int(channels[joint]) for joint in ('thigh', 'knee')}
                for name, channels in legs.items() if name in LEGS}
    config = _load_config()
    config['legs'] = snapshot
    _save_config(config)
    for name, channels in snapshot.items():
        LEGS[name].update(channels)


def write_leg_signs(signs):
    """Persist per-leg direction signs to CONFIG_PATH so it survives `bricq update`."""
    snapshot = {name: int(sign) for name, sign in signs.items()
                if name in LEG_SIGNS and int(sign) in (-1, 1)}
    config = _load_config()
    config['leg_signs'] = snapshot
    _save_config(config)
    LEG_SIGNS.update(snapshot)


def write_servo_trims(trims):
    """Persist per-channel servo trims to CONFIG_PATH so it survives `bricq update`."""
    # JSON requires string keys; `_apply_config` converts them back to int on load.
    snapshot = {str(channel): int(trim) for channel, trim in trims.items()
                if int(channel) in SERVO_TRIMS}
    config = _load_config()
    config['servo_trims'] = snapshot
    _save_config(config)
    for channel_key, trim in snapshot.items():
        SERVO_TRIMS[int(channel_key)] = trim


_apply_config()
