"""Single source of truth for hardware wiring and the ServoBus abstraction.

Modes (see modes/) import LEGS and ServoBus from here. Add a new leg's channels
once wired — all downstream code picks it up without changes.

The real `AdafruitServoBus` imports only when adafruit-circuitpython-servokit is
installed (the Pi). On a dev machine the import fails silently and `default_bus()`
returns a `FakeServoBus` — safe to run routes without hardware.

LEGS and STAND_POSE values below are first-run defaults. If a calibration file
exists at CONFIG_PATH (outside the release dir, so it survives `bricq update`),
its contents override these defaults at import time. Writes go through
`write_stand_pose` / `write_legs`."""
import json
import os
from pathlib import Path


CONFIG_PATH = Path(os.environ.get(
    'BRICQ_CALIBRATION_FILE',
    Path.home() / '.local/share/bricq/calibration.json',
))


LEGS = {
    'front-left':  {'knee': 13, 'thigh': 15},
    'front-right': {'knee': 2,  'thigh': 0},
    'back-left':   {'knee': 9,  'thigh': 11},
    'back-right':  {'knee': 6,  'thigh': 4},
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
# Negative values put the thigh back and the knee pointing forward — the
# Boston-Dynamics-Spot-style stance, elbows-under-shoulders, that's more stable
# than the mirror "elbow-forward / knee-back" configuration.
STAND_POSE = {'thigh': -27, 'knee': -15}

# Per-leg body-frame offset added on top of STAND_POSE before sign-flip.
# Compensates for residual mechanical asymmetry once SERVO_TRIMS has pinned
# each servo's zero: even with perfect zeros, leg-length and linkage variations
# mean one chosen STAND_POSE won't land all four feet at the same height.
# Same sign convention for left and right — operator doesn't mentally flip.
# Tune live in `bricq holdcal`.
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


def write_stand_pose(pose):
    """Persist STAND_POSE to CONFIG_PATH so it survives `bricq update`."""
    thigh = int(pose['thigh'])
    knee = int(pose['knee'])
    config = _load_config()
    config['stand_pose'] = {'thigh': thigh, 'knee': knee}
    _save_config(config)
    STAND_POSE['thigh'] = thigh
    STAND_POSE['knee'] = knee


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
