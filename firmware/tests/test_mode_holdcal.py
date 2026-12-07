"""Route-level tests for the holdcal Flask app, using a FakeServoBus."""
import pytest

import hardware
from modes import holdcal


@pytest.fixture(autouse=True)
def _reset_offsets():
    """Holdcal mutates hardware.LEG_OFFSETS in place; isolate tests."""
    saved = {name: dict(entry) for name, entry in hardware.LEG_OFFSETS.items()}
    yield
    for name, entry in saved.items():
        hardware.LEG_OFFSETS[name] = dict(entry)


@pytest.fixture
def bus():
    return hardware.FakeServoBus()


@pytest.fixture
def client(bus):
    app = holdcal.create_app(bus)
    return app.test_client()


def test_startup_does_not_engage_servos(bus):
    holdcal.create_app(bus)
    # Nothing commanded until the operator presses Engage.
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions.get(channel) is None


def test_state_reports_all_four_legs_and_pose(client):
    body = client.get('/state').get_json()
    assert body['stand_pose'] == hardware.STAND_POSE
    names = {leg['leg'] for leg in body['legs']}
    assert names == set(hardware.LEG_SIGNS)
    assert body['engaged'] is False


def test_engage_applies_stand_pose_to_every_leg(client, bus):
    response = client.post('/engage')
    assert response.status_code == 200
    assert response.get_json()['engaged'] is True
    # Right side: unflipped stand pose.
    assert bus.positions[0] == hardware.STAND_POSE['thigh']
    assert bus.positions[2] == hardware.STAND_POSE['knee']
    assert bus.positions[4] == hardware.STAND_POSE['thigh']
    assert bus.positions[6] == hardware.STAND_POSE['knee']
    # Left side: sign-flipped stand pose.
    assert bus.positions[15] == -hardware.STAND_POSE['thigh']
    assert bus.positions[13] == -hardware.STAND_POSE['knee']
    assert bus.positions[11] == -hardware.STAND_POSE['thigh']
    assert bus.positions[9] == -hardware.STAND_POSE['knee']


def test_offset_updates_hardware_and_responds_with_new_dict(client):
    response = client.post('/offset', json={'leg': 'front-right', 'joint': 'thigh', 'offset': 5})
    assert response.status_code == 200
    body = response.get_json()
    fr = next(leg for leg in body['legs'] if leg['leg'] == 'front-right')
    assert fr['thigh_offset'] == 5
    assert hardware.LEG_OFFSETS['front-right']['thigh'] == 5
    assert "'front-right': {'thigh': 5, 'knee': 0}" in body['offsets_dict_literal']


def test_offset_moves_servo_live_only_when_engaged(client, bus):
    # Not engaged — offset alone doesn't move the servo.
    client.post('/offset', json={'leg': 'front-right', 'joint': 'thigh', 'offset': 7})
    assert bus.positions.get(0) is None
    # Engage, then the next offset takes effect immediately.
    client.post('/engage')
    assert bus.positions[0] == hardware.STAND_POSE['thigh'] + 7
    client.post('/offset', json={'leg': 'front-right', 'joint': 'thigh', 'offset': -3})
    assert bus.positions[0] == hardware.STAND_POSE['thigh'] - 3


def test_offset_on_left_leg_applies_sign_flip(client, bus):
    client.post('/engage')
    client.post('/offset', json={'leg': 'front-left', 'joint': 'knee', 'offset': 4})
    # front-left knee is channel 13, sign -1. Commanded = -(STAND_POSE.knee + 4).
    assert bus.positions[13] == -(hardware.STAND_POSE['knee'] + 4)


def test_release_frees_every_channel_and_disengages(client, bus):
    client.post('/engage')
    response = client.post('/release')
    assert response.status_code == 200
    assert response.get_json()['engaged'] is False
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions[channel] is None


def test_offset_rejects_out_of_range(client):
    response = client.post('/offset', json={'leg': 'front-right', 'joint': 'thigh', 'offset': 100})
    assert response.status_code == 400


def test_offset_rejects_unknown_leg(client):
    response = client.post('/offset', json={'leg': 'center-middle', 'joint': 'thigh', 'offset': 0})
    assert response.status_code == 400


def test_offset_rejects_unknown_joint(client):
    response = client.post('/offset', json={'leg': 'front-right', 'joint': 'ankle', 'offset': 0})
    assert response.status_code == 400


def test_offset_rejects_boolean(client):
    response = client.post('/offset', json={'leg': 'front-right', 'joint': 'thigh', 'offset': True})
    assert response.status_code == 400


def test_offsets_dict_literal_is_python_parseable(client):
    client.post('/offset', json={'leg': 'front-right', 'joint': 'thigh', 'offset': 5})
    client.post('/offset', json={'leg': 'back-left',   'joint': 'knee',  'offset': -3})
    literal = client.get('/state').get_json()['offsets_dict_literal']
    namespace = {}
    exec(literal, namespace)
    assert namespace['LEG_OFFSETS']['front-right']['thigh'] == 5
    assert namespace['LEG_OFFSETS']['back-left']['knee'] == -3


def test_health_reports_holdcal_mode_and_armed_follows_engage(client):
    assert client.get('/health').get_json() == {'healthy': True, 'armed': False, 'mode': 'holdcal'}
    client.post('/engage')
    assert client.get('/health').get_json()['armed'] is True
    client.post('/release')
    assert client.get('/health').get_json()['armed'] is False


def test_index_returns_html(client):
    response = client.get('/')
    assert response.status_code == 200
    assert b'<!doctype html>' in response.data.lower()


def test_shutdown_releases_all(bus):
    app = holdcal.create_app(bus)
    app.test_client().post('/engage')
    holdcal.release_all(app)
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions[channel] is None
