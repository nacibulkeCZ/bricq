"""Route-level tests for the servotest Flask app.

Narrow scope: lock in that `/save` routes through the injected persistence
callback (not source-file rewriting) and that `/assign` / `/sign` mutate the
in-session wiring + hardware module together. Driver-thread behavior is left
untested — it's an infinite loop and the test bus has no way to observe timing.
"""
import pytest
import json

import hardware
from modes import servotest


@pytest.fixture
def bus():
    return hardware.FakeServoBus()


@pytest.fixture(autouse=True)
def restore_hardware_state():
    saved_legs = {name: dict(channels) for name, channels in hardware.LEGS.items()}
    saved_signs = dict(hardware.LEG_SIGNS)
    yield
    for name, channels in saved_legs.items():
        hardware.LEGS[name] = dict(channels)
    hardware.LEG_SIGNS.clear()
    hardware.LEG_SIGNS.update(saved_signs)


def test_save_invokes_callback_with_current_legs_and_signs(bus):
    captured = []
    app = servotest.create_app(
        bus, save=lambda legs, signs: captured.append((legs, signs)))
    client = app.test_client()
    client.post('/assign', json={'leg': 'front-right', 'joint': 'thigh', 'channel': 5})
    client.post('/sign', json={'leg': 'front-left', 'sign': 1})
    assert len(captured) == 2  # Each edit already saved without /save.
    assert captured[0][0]['front-right']['thigh'] == 5
    assert captured[1][1]['front-left'] == 1
    captured.clear()

    response = client.post('/save')

    assert response.status_code == 200
    assert len(captured) == 1
    legs, signs = captured[0]
    assert legs['front-right']['thigh'] == 5
    assert signs['front-left'] == 1


def test_save_without_callback_is_a_bad_request(bus):
    app = servotest.create_app(bus)
    client = app.test_client()

    response = client.post('/save')

    assert response.status_code == 400
    assert 'disabled' in response.get_json()['error'].lower()


def test_save_surfaces_os_error_as_bad_request(bus):
    def boom(_legs, _signs):
        raise OSError('read-only filesystem')

    app = servotest.create_app(bus, save=boom)
    client = app.test_client()

    response = client.post('/save')

    assert response.status_code == 400
    assert 'read-only filesystem' in response.get_json()['error']


def test_assign_swaps_channels_when_target_is_already_owned(bus):
    app = servotest.create_app(bus)
    client = app.test_client()

    # Reassigning FR thigh to FR knee's current channel should swap the two.
    fr_thigh_before = hardware.LEGS['front-right']['thigh']
    fr_knee_before = hardware.LEGS['front-right']['knee']
    response = client.post('/assign', json={'leg': 'front-right', 'joint': 'thigh',
                                            'channel': fr_knee_before})

    assert response.status_code == 200
    assert hardware.LEGS['front-right']['thigh'] == fr_knee_before
    assert hardware.LEGS['front-right']['knee'] == fr_thigh_before


def test_sign_rejects_values_outside_pm_one(bus):
    app = servotest.create_app(bus)
    client = app.test_client()

    response = client.post('/sign', json={'leg': 'front-left', 'sign': 0})

    assert response.status_code == 400


def test_autosaved_swap_and_sign_reload_without_manual_save(bus, tmp_path, monkeypatch):
    monkeypatch.setattr(hardware, 'CONFIG_PATH', tmp_path / 'calibration.json')
    preserved = {'stand_pose': dict(hardware.STAND_POSE),
                 'leg_offsets': hardware.LEG_OFFSETS,
                 'servo_trims': {str(k): v for k, v in hardware.SERVO_TRIMS.items()}}
    hardware.CONFIG_PATH.write_text(json.dumps(preserved))
    original = {name: dict(channels) for name, channels in hardware.LEGS.items()}
    original_signs = dict(hardware.LEG_SIGNS)
    client = servotest.create_app(bus, save=servotest._save_wiring).test_client()
    target = original['back-left']['knee']
    response = client.post('/assign', json={'leg': 'front-right', 'joint': 'thigh', 'channel': target})
    assert response.status_code == 200
    assert client.post('/sign', json={'leg': 'front-left', 'sign': 1}).status_code == 200
    saved = json.loads(hardware.CONFIG_PATH.read_text())
    assert saved['legs']['front-right']['thigh'] == target
    assert saved['legs']['back-left']['knee'] == original['front-right']['thigh']
    for key, value in preserved.items():
        assert saved[key] == value
    # Simulate the module starting with source defaults in a new release.
    monkeypatch.setattr(hardware, 'LEGS', original)
    monkeypatch.setattr(hardware, 'LEG_SIGNS', original_signs)
    hardware._apply_config()
    state = servotest.create_app(bus).test_client().get('/state').json
    assert next(row for row in state['servos'] if row['slot'] == 'front-right/thigh')['channel'] == target
    assert hardware.LEG_SIGNS['front-left'] == 1


@pytest.mark.parametrize('route,payload', [
    ('/assign', {'leg': 'front-right', 'joint': 'thigh', 'channel': 5}),
    ('/sign', {'leg': 'front-left', 'sign': 1}),
])
def test_failed_autosave_keeps_mapping_and_file(bus, tmp_path, monkeypatch, route, payload):
    monkeypatch.setattr(hardware, 'CONFIG_PATH', tmp_path / 'calibration.json')
    servotest._save_wiring(hardware.LEGS, hardware.LEG_SIGNS)
    original_file = hardware.CONFIG_PATH.read_text()
    original_legs = {name: dict(channels) for name, channels in hardware.LEGS.items()}
    original_signs = dict(hardware.LEG_SIGNS)
    client = servotest.create_app(bus, save=servotest._save_wiring).test_client()
    before = client.get('/state').json

    def fail_replace(*_):
        raise OSError('disk full')

    monkeypatch.setattr(hardware.os, 'replace', fail_replace)
    response = client.post(route, json=payload)
    assert response.status_code == 400
    assert 'change not applied' in response.json['error']
    assert client.get('/state').json == before
    assert hardware.LEGS == original_legs
    assert hardware.LEG_SIGNS == original_signs
    assert hardware.CONFIG_PATH.read_text() == original_file
    assert all(call[0] == 'release' for call in bus.calls)


@pytest.mark.parametrize('fail_on', [1, 2])
def test_release_failure_does_not_commit_wiring(bus, tmp_path, monkeypatch, fail_on):
    monkeypatch.setattr(hardware, 'CONFIG_PATH', tmp_path / 'calibration.json')
    servotest._save_wiring(hardware.LEGS, hardware.LEG_SIGNS)
    saved = hardware.CONFIG_PATH.read_text()
    original = {name: dict(channels) for name, channels in hardware.LEGS.items()}
    app = servotest.create_app(bus, save=servotest._save_wiring)
    client = app.test_client()
    active = app.config['SERVOTEST_ACTIVE']
    active['front-right/thigh'] = active['back-left/knee'] = True
    calls = []

    def fail_release(channel):
        calls.append(channel)
        if len(calls) == fail_on:
            raise OSError('I2C failure')

    monkeypatch.setattr(bus, 'release', fail_release)
    response = client.post('/assign', json={'leg': 'front-right', 'joint': 'thigh',
                                           'channel': original['back-left']['knee']})
    assert response.status_code == 400
    assert 'wiring unchanged' in response.json['error']
    assert hardware.LEGS == original == app.config['SERVOTEST_LEGS']
    assert hardware.CONFIG_PATH.read_text() == saved
    assert not active['front-right/thigh']
    assert not active['back-left/knee']


def test_boolean_sign_is_rejected_without_saving(bus):
    saves = []
    client = servotest.create_app(bus, save=lambda *args: saves.append(args)).test_client()
    assert client.post('/sign', json={'leg': 'front-left', 'sign': True}).status_code == 400
    assert saves == []
