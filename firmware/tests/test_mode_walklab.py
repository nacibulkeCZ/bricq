"""Route-level tests for the walklab Flask app."""
import time

import pytest

import hardware
from modes import walklab
from modes import _walklab_planner as planner
from modes import _walklab_runner as runner


@pytest.fixture
def bus():
    return hardware.FakeServoBus()


@pytest.fixture
def client(bus):
    return walklab.create_app(bus).test_client()


def test_health_reports_walklab_mode(client):
    body = client.get('/health').get_json()
    assert body['mode'] == 'walklab'
    assert body['armed'] is False


def test_index_returns_html(client):
    response = client.get('/')
    assert response.status_code == 200
    assert b'walklab' in response.data.lower()


def test_state_lists_plan_catalog_and_legs(client):
    body = client.get('/state').get_json()
    assert set(body['plan_catalog']) == {
        'reference_hold', 'unloaded_line', 'body_shift',
        'lift_and_replace', 'single_placement', 'one_cycle'}
    assert set(body['legs']) == set(hardware.LEG_SIGNS)
    assert 'current_fingerprint' in body


def test_preview_rejects_unknown_plan(client):
    response = client.post('/preview', json={'plan': 'gallop'})
    assert response.status_code == 400
    assert 'plan must be one of' in response.get_json()['error']


def test_preview_rejects_non_finite_number(client):
    response = client.post(
        '/preview', json={'plan': 'body_shift', 'params': {'forward_mm': float('inf')}})
    assert response.status_code == 400


def test_preview_returns_plan_id_and_frame_count(client):
    response = client.post(
        '/preview', json={'plan': 'reference_hold', 'params': {'seconds': 0.2}})
    assert response.status_code == 200
    body = response.get_json()
    assert 'plan_id' in body
    assert body['frames'] > 0
    assert body['state']['state'] == 'previewed'


def test_arm_without_matching_plan_id_is_400(client):
    client.post('/preview', json={'plan': 'reference_hold'})
    response = client.post('/arm', json={'plan_id': 'wrong'})
    assert response.status_code == 400


def test_arm_with_correct_plan_id_advances_state(client):
    preview = client.post('/preview', json={'plan': 'reference_hold'}).get_json()
    response = client.post('/arm', json={'plan_id': preview['plan_id']})
    assert response.status_code == 200
    assert response.get_json()['armed'] is True


def test_run_without_armed_state_is_rejected(client):
    response = client.post('/run', json={})
    # Not armed → PlanError → mapped to 400 by the error handler.
    assert response.status_code == 400


def test_run_while_running_returns_409(client):
    preview = client.post(
        '/preview', json={'plan': 'reference_hold', 'params': {'seconds': 0.5}}).get_json()
    client.post('/arm', json={'plan_id': preview['plan_id']})
    first = client.post('/run', json={})
    assert first.status_code == 200
    second = client.post('/run', json={})
    # Second run while first still active → PlanError('Worker already running.')
    # mapped to 409 by the error handler.
    assert second.status_code == 409
    client.post('/stop')


def test_full_flow_preview_arm_run_completes(client, bus):
    preview = client.post(
        '/preview', json={'plan': 'reference_hold', 'params': {'seconds': 0.1}}).get_json()
    client.post('/arm', json={'plan_id': preview['plan_id']})
    run_resp = client.post('/run', json={})
    assert run_resp.status_code == 200
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        state = client.get('/state').get_json()
        if not state['running']:
            break
        time.sleep(0.02)
    assert state['frames_written'] > 0
    # Reference hold with a 100 ms duration writes at least one frame of
    # stand-pose commands to every wired channel.
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions[channel] is not None


def test_release_latches_and_blocks_further_preview(client, bus):
    client.post('/release')
    response = client.post('/preview', json={'plan': 'reference_hold'})
    assert response.status_code == 400
    assert 'released' in response.get_json()['error'].lower()
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions[channel] is None


def test_preview_rejects_unknown_leg_in_params(client):
    response = client.post(
        '/preview',
        json={'plan': 'unloaded_line', 'params': {'leg': 'middle-up'}})
    assert response.status_code == 400
    assert 'leg must be one of' in response.get_json()['error']


def test_csv_returns_header_and_rows(client):
    client.post('/preview', json={'plan': 'reference_hold', 'params': {'seconds': 0.1}})
    response = client.get('/csv')
    assert response.status_code == 200
    assert response.mimetype == 'text/csv'
    body = response.get_data(as_text=True)
    assert body.startswith('frame,t,leg,thigh_deg,knee_deg')
    assert 'front-left' in body
