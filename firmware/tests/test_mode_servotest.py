"""Route-level tests for the servotest Flask app.

Narrow scope: lock in that `/save` routes through the injected persistence
callback (not source-file rewriting) and that `/assign` / `/sign` mutate the
in-session wiring + hardware module together. Driver-thread behavior is left
untested — it's an infinite loop and the test bus has no way to observe timing.
"""
import pytest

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

    # front-right thigh default is 0; front-right knee default is 2.
    # Reassigning thigh to 2 should swap the two.
    response = client.post('/assign', json={'leg': 'front-right', 'joint': 'thigh', 'channel': 2})

    assert response.status_code == 200
    assert hardware.LEGS['front-right']['thigh'] == 2
    assert hardware.LEGS['front-right']['knee'] == 0


def test_sign_rejects_values_outside_pm_one(bus):
    app = servotest.create_app(bus)
    client = app.test_client()

    response = client.post('/sign', json={'leg': 'front-left', 'sign': 0})

    assert response.status_code == 400
