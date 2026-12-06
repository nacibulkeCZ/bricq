"""Single source of truth for hardware wiring and the ServoBus abstraction.

Modes (see modes/) import LEGS and ServoBus from here. Add a new leg's channels
once wired — all downstream code picks it up without changes.

The real `AdafruitServoBus` imports only when adafruit-circuitpython-servokit is
installed (the Pi). On a dev machine the import fails silently and `default_bus()`
returns a `FakeServoBus` — safe to run routes without hardware.

Mutable constants (LEGS, SERVO_TRIMS, LEG_OFFSETS, STAND_POSE) are live-tunable
via calibrate/holdcal/stand/servotest. Those modes mutate the dicts in memory
and call `persist()` to rewrite this file so the values survive a restart."""
import os as _os
import re as _re
from threading import Lock as _Lock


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
STAND_POSE = {'thigh': 27, 'knee': 15}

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
SERVO_TRIMS = {0: 14, 2: 0, 4: -3, 6: -14, 9: -16, 11: 20, 13: -8, 15: -13}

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


# Flip to False in tests so routes that persist don't rewrite this file.
PERSIST_ENABLED = True
_SOURCE_PATH = _os.path.abspath(__file__)
_PERSIST_LOCK = _Lock()


def persist():
    """Rewrite the in-source literals for LEGS, LEG_SIGNS, SERVO_TRIMS,
    LEG_OFFSETS and STAND_POSE from the current module state so a restart
    loads the same values. Atomic (tmp + os.replace). Called from tuning
    modes after each change."""
    if not PERSIST_ENABLED:
        return
    with _PERSIST_LOCK:
        with open(_SOURCE_PATH, 'r', encoding='utf-8') as f:
            text = f.read()
        text = _rewrite_legs(text)
        text = _rewrite_leg_signs(text)
        text = _rewrite_servo_trims(text)
        text = _rewrite_leg_offsets(text)
        text = _rewrite_stand_pose(text)
        tmp = _SOURCE_PATH + '.tmp'
        with open(tmp, 'w', encoding='utf-8') as f:
            f.write(text)
        _os.replace(tmp, _SOURCE_PATH)


def _rewrite_legs(text):
    width = max(len(name) for name in LEGS)
    lines = ['LEGS = {']
    for name, channels in LEGS.items():
        prefix = ("'%s':" % name).ljust(width + 4)
        lines.append("    %s {'knee': %d, 'thigh': %d},"
                     % (prefix, channels['knee'], channels['thigh']))
    lines.append('}')
    return _replace_block(text, 'LEGS', '\n'.join(lines), multiline=True)


def _rewrite_leg_signs(text):
    width = max(len(name) for name in LEG_SIGNS)
    lines = ['LEG_SIGNS = {']
    for name, sign in LEG_SIGNS.items():
        prefix = ("'%s':" % name).ljust(width + 4)
        lines.append("    %s %+d," % (prefix, sign))
    lines.append('}')
    return _replace_block(text, 'LEG_SIGNS', '\n'.join(lines), multiline=True)


def _rewrite_leg_offsets(text):
    width = max(len(name) for name in LEG_OFFSETS)
    lines = ['LEG_OFFSETS = {']
    for name, offs in LEG_OFFSETS.items():
        prefix = ("'%s':" % name).ljust(width + 4)
        lines.append("    %s {'thigh': %d, 'knee': %d},"
                     % (prefix, offs.get('thigh', 0), offs.get('knee', 0)))
    lines.append('}')
    return _replace_block(text, 'LEG_OFFSETS', '\n'.join(lines), multiline=True)


def _rewrite_servo_trims(text):
    channels = sorted({ch for leg in LEGS.values() for ch in leg.values()})
    new_trims = {ch: SERVO_TRIMS.get(ch, 0) for ch in channels}
    SERVO_TRIMS.clear()
    SERVO_TRIMS.update(new_trims)
    body = ', '.join('%d: %d' % (ch, new_trims[ch]) for ch in channels)
    return _replace_block(text, 'SERVO_TRIMS',
                          'SERVO_TRIMS = {' + body + '}', multiline=False)


def _rewrite_stand_pose(text):
    body = "'thigh': %d, 'knee': %d" % (STAND_POSE['thigh'], STAND_POSE['knee'])
    return _replace_block(text, 'STAND_POSE',
                          'STAND_POSE = {' + body + '}', multiline=False)


def _replace_block(text, name, replacement, multiline):
    if multiline:
        pattern = r'^' + _re.escape(name) + r' = \{\n(?:    .*\n)+\}'
    else:
        pattern = r'^' + _re.escape(name) + r' = \{[^\n]*\}'
    new, n = _re.subn(pattern, lambda _: replacement, text,
                      count=1, flags=_re.MULTILINE)
    if n != 1:
        raise RuntimeError('Could not locate %s in hardware.py' % name)
    return new
