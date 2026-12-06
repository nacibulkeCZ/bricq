"""Tests for the hardware abstraction (ServoBus, LEGS, resolve_leg)."""
import pytest

import hardware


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
    assert hardware.ANGLE_RANGE == (-60, 60)


def test_pulse_width_range_matches_reference_servos():
    assert hardware.PULSE_WIDTH_RANGE == (600, 2400)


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
