"""Tests for the hardware abstraction (ServoBus, LEGS, resolve_leg)."""
import json
from pathlib import Path

import pytest

import hardware


@pytest.fixture(autouse=True)
def isolate_config(tmp_path, monkeypatch):
    """Point hardware at a throwaway calibration file so tests never touch the real one."""
    monkeypatch.setattr(hardware, 'CONFIG_PATH', tmp_path / 'calibration.json')
    saved_pose = dict(hardware.STAND_POSE)
    saved_legs = {name: dict(channels) for name, channels in hardware.LEGS.items()}
    saved_signs = dict(hardware.LEG_SIGNS)
    saved_trims = dict(hardware.SERVO_TRIMS)
    yield tmp_path
    hardware.STAND_POSE.clear()
    hardware.STAND_POSE.update(saved_pose)
    for name, channels in saved_legs.items():
        hardware.LEGS[name] = dict(channels)
    hardware.LEG_SIGNS.clear()
    hardware.LEG_SIGNS.update(saved_signs)
    hardware.SERVO_TRIMS.clear()
    hardware.SERVO_TRIMS.update(saved_trims)


def test_fake_servo_bus_records_set_and_release():
    bus = hardware.FakeServoBus()

    bus.set_angle(0, 15)
    bus.set_angle(2, -30)
    bus.release(0)

    assert bus.positions == {0: 15, 2: -30, 0: None} or bus.positions == {0: None, 2: -30}
    assert ('set', 0, 15) in bus.calls
    assert ('set', 2, -30) in bus.calls
    assert ('release', 0) in bus.calls


def test_fake_servo_bus_tracks_latest_position():
    bus = hardware.FakeServoBus()
    bus.set_angle(0, 15)
    bus.set_angle(0, 45)

    assert bus.positions[0] == 45


def test_legs_defines_all_four_quadruped_legs():
    assert set(hardware.LEGS) == {'front-left', 'front-right', 'back-left', 'back-right'}


def test_front_right_is_wired_to_known_channels():
    assert hardware.LEGS['front-right'] == {'knee': 0, 'thigh': 2}


def test_other_legs_are_placeholders_until_wired():
    for name in ('front-left', 'back-left', 'back-right'):
        channels = hardware.LEGS[name]
        assert set(channels) == {'knee', 'thigh'}
        assert all(ch is None for ch in channels.values()), (
            f'{name} appears to be wired; update test if that is intentional'
        )


def test_resolve_leg_returns_channel_map_for_wired_leg():
    assert hardware.resolve_leg('front-right') == {'knee': 0, 'thigh': 2}


def test_resolve_leg_rejects_unknown_name():
    with pytest.raises(ValueError, match='Unknown leg'):
        hardware.resolve_leg('center-middle')


def test_resolve_leg_rejects_unwired_leg():
    with pytest.raises(ValueError, match='not wired'):
        hardware.resolve_leg('front-left')


def test_default_bus_returns_fake_when_adafruit_unavailable(monkeypatch):
    monkeypatch.setattr(hardware, 'AdafruitServoBus', None)
    bus = hardware.default_bus()
    assert isinstance(bus, hardware.FakeServoBus)


def test_angle_range_is_signed_degrees():
    assert hardware.ANGLE_RANGE == (-90, 90)


def test_pulse_width_range_matches_reference_servos():
    assert hardware.PULSE_WIDTH_RANGE == (500, 2500)


def test_stand_pose_for_returns_stand_pose_when_leg_has_no_offset():
    saved = dict(hardware.LEG_OFFSETS['front-right'])
    hardware.LEG_OFFSETS['front-right'] = {'thigh': 0, 'knee': 0}
    try:
        assert hardware.stand_pose_for('front-right') == dict(hardware.STAND_POSE)
    finally:
        hardware.LEG_OFFSETS['front-right'] = saved


def test_stand_pose_for_applies_per_leg_offset_in_body_frame():
    saved = dict(hardware.LEG_OFFSETS['front-left'])
    hardware.LEG_OFFSETS['front-left'] = {'thigh': 3, 'knee': -5}
    try:
        expected = {
            'thigh': hardware.STAND_POSE['thigh'] + 3,
            'knee':  hardware.STAND_POSE['knee']  - 5,
        }
        assert hardware.stand_pose_for('front-left') == expected
    finally:
        hardware.LEG_OFFSETS['front-left'] = saved


def test_write_stand_pose_persists_to_config_and_updates_memory(isolate_config):
    hardware.write_stand_pose({'thigh': 32, 'knee': -5})

    assert hardware.STAND_POSE == {'thigh': 32, 'knee': -5}
    data = json.loads(hardware.CONFIG_PATH.read_text(encoding='utf-8'))
    assert data['stand_pose'] == {'thigh': 32, 'knee': -5}


def test_write_stand_pose_preserves_other_config_keys(isolate_config):
    hardware.CONFIG_PATH.parent.mkdir(parents=True, exist_ok=True)
    hardware.CONFIG_PATH.write_text(
        json.dumps({'legs': {'front-left': {'knee': 1, 'thigh': 3}}, 'stand_pose': {'thigh': 1, 'knee': 2}}),
        encoding='utf-8',
    )

    hardware.write_stand_pose({'thigh': 40, 'knee': 10})

    data = json.loads(hardware.CONFIG_PATH.read_text(encoding='utf-8'))
    assert data['stand_pose'] == {'thigh': 40, 'knee': 10}
    assert data['legs'] == {'front-left': {'knee': 1, 'thigh': 3}}


def test_write_leg_signs_persists_direction_and_updates_memory(isolate_config):
    new_signs = {'front-left': 1, 'front-right': -1, 'back-left': 1, 'back-right': -1}

    hardware.write_leg_signs(new_signs)

    for name, sign in new_signs.items():
        assert hardware.LEG_SIGNS[name] == sign
    data = json.loads(hardware.CONFIG_PATH.read_text(encoding='utf-8'))
    assert data['leg_signs'] == new_signs


def test_write_leg_signs_rejects_non_pm_one_values(isolate_config):
    baseline = dict(hardware.LEG_SIGNS)

    hardware.write_leg_signs({'front-left': 0, 'front-right': 2, 'back-left': -1, 'back-right': 1})

    # Invalid entries are dropped; valid ones apply.
    data = json.loads(hardware.CONFIG_PATH.read_text(encoding='utf-8'))
    assert data['leg_signs'] == {'back-left': -1, 'back-right': 1}
    assert hardware.LEG_SIGNS['front-left'] == baseline['front-left']
    assert hardware.LEG_SIGNS['front-right'] == baseline['front-right']
    assert hardware.LEG_SIGNS['back-left'] == -1
    assert hardware.LEG_SIGNS['back-right'] == 1


def test_write_servo_trims_persists_and_updates_memory(isolate_config):
    hardware.write_servo_trims({0: 6, 2: 0, 4: 16, 6: 11, 9: -11, 11: -19, 13: -6, 15: -10})

    assert hardware.SERVO_TRIMS == {0: 6, 2: 0, 4: 16, 6: 11, 9: -11, 11: -19, 13: -6, 15: -10}
    data = json.loads(hardware.CONFIG_PATH.read_text(encoding='utf-8'))
    # JSON keys are strings — load path converts back to int on read.
    assert data['servo_trims'] == {'0': 6, '2': 0, '4': 16, '6': 11,
                                   '9': -11, '11': -19, '13': -6, '15': -10}


def test_write_servo_trims_ignores_unknown_channels(isolate_config):
    baseline = dict(hardware.SERVO_TRIMS)
    hardware.write_servo_trims({0: 5, 99: 10})

    data = json.loads(hardware.CONFIG_PATH.read_text(encoding='utf-8'))
    assert data['servo_trims'] == {'0': 5}
    assert hardware.SERVO_TRIMS[0] == 5
    # Other channels untouched.
    for channel, value in baseline.items():
        if channel != 0:
            assert hardware.SERVO_TRIMS[channel] == value


def test_apply_config_loads_servo_trims_with_string_keys(isolate_config):
    hardware.CONFIG_PATH.parent.mkdir(parents=True, exist_ok=True)
    hardware.CONFIG_PATH.write_text(json.dumps({
        'servo_trims': {'0': 3, '15': -7, 'bogus': 1},
    }), encoding='utf-8')

    hardware._apply_config()

    assert hardware.SERVO_TRIMS[0] == 3
    assert hardware.SERVO_TRIMS[15] == -7


def test_apply_config_loads_leg_signs(isolate_config):
    hardware.CONFIG_PATH.parent.mkdir(parents=True, exist_ok=True)
    hardware.CONFIG_PATH.write_text(json.dumps({
        'leg_signs': {'front-left': 1, 'back-right': -1, 'bogus': 1},
    }), encoding='utf-8')

    hardware._apply_config()

    assert hardware.LEG_SIGNS['front-left'] == 1
    assert hardware.LEG_SIGNS['back-right'] == -1
    assert 'bogus' not in hardware.LEG_SIGNS


def test_write_legs_persists_channel_assignment_and_updates_memory(isolate_config):
    new_legs = {
        'front-left':  {'knee': 7, 'thigh': 8},
        'front-right': {'knee': 1, 'thigh': 2},
        'back-left':   {'knee': 3, 'thigh': 4},
        'back-right':  {'knee': 5, 'thigh': 6},
    }

    hardware.write_legs(new_legs)

    for name, channels in new_legs.items():
        assert hardware.LEGS[name] == channels
    data = json.loads(hardware.CONFIG_PATH.read_text(encoding='utf-8'))
    assert data['legs'] == new_legs


def test_apply_config_loads_overrides_from_calibration_file(isolate_config):
    hardware.CONFIG_PATH.parent.mkdir(parents=True, exist_ok=True)
    hardware.CONFIG_PATH.write_text(json.dumps({
        'stand_pose': {'thigh': 99, 'knee': -40},
        'legs': {'front-right': {'knee': 14, 'thigh': 12}},
    }), encoding='utf-8')

    hardware._apply_config()

    assert hardware.STAND_POSE == {'thigh': 99, 'knee': -40}
    assert hardware.LEGS['front-right'] == {'knee': 14, 'thigh': 12}


def test_apply_config_is_a_noop_when_file_missing(isolate_config):
    baseline_pose = dict(hardware.STAND_POSE)
    baseline_legs = {name: dict(channels) for name, channels in hardware.LEGS.items()}

    assert not hardware.CONFIG_PATH.exists()
    hardware._apply_config()

    assert hardware.STAND_POSE == baseline_pose
    assert hardware.LEGS == baseline_legs


def test_apply_config_ignores_unknown_leg_names(isolate_config):
    hardware.CONFIG_PATH.parent.mkdir(parents=True, exist_ok=True)
    hardware.CONFIG_PATH.write_text(json.dumps({
        'legs': {'center-middle': {'knee': 1, 'thigh': 2}},
    }), encoding='utf-8')
    baseline_legs = {name: dict(channels) for name, channels in hardware.LEGS.items()}

    hardware._apply_config()

    assert hardware.LEGS == baseline_legs
