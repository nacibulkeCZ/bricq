"""Route-level tests for the walktester Flask app + Walker state machine."""
import time

import pytest

import hardware
from modes import walktester
from modes import _walklab_planner as planner


@pytest.fixture
def bus():
    return hardware.FakeServoBus()


@pytest.fixture
def client(bus):
    return walktester.create_app(bus).test_client()


# ---- health, state ----

def test_health_reports_walktester_mode(client):
    body = client.get('/health').get_json()
    assert body['mode'] == 'walktester'


def test_index_returns_html(client):
    response = client.get('/')
    assert response.status_code == 200
    assert b'walktester' in response.data.lower()


def test_state_reports_ranges_and_defaults(client):
    body = client.get('/state').get_json()
    assert body['running'] is False
    assert body['released'] is False
    assert body['forward_range'] == list(walktester.FORWARD_RANGE_MM)
    assert body['turn_range'] == list(walktester.TURN_RANGE)
    assert body['forward_mm'] == 0.0
    assert body['turn_rate'] == 0.0


# ---- input validation ----

def test_start_rejects_forward_out_of_range(client):
    response = client.post('/start', json={'forward_mm': 500.0})
    assert response.status_code == 400


def test_start_rejects_turn_out_of_range(client):
    response = client.post('/start', json={'turn_rate': 2.0})
    assert response.status_code == 400


def test_start_rejects_non_finite_speed(client):
    response = client.post('/start', json={'speed': float('inf')})
    assert response.status_code == 400


def test_control_rejects_non_finite_forward(client):
    response = client.post('/control', json={'forward_mm': float('nan')})
    assert response.status_code == 400


def test_control_updates_live_inputs(client):
    client.post('/control', json={'forward_mm': 10.0, 'turn_rate': 0.5, 'speed': 1.5})
    body = client.get('/state').get_json()
    assert body['forward_mm'] == 10.0
    assert body['turn_rate'] == 0.5
    assert body['speed'] == 1.5


# ---- lifecycle ----

def test_start_sets_running_and_writes_frames(client, bus):
    # Start at forward=0, turn=0 — robot cycles but with zero-stride plans
    # (effectively holds stand pose). Confirms the worker runs and stops
    # cleanly on demand.
    response = client.post('/start', json={'forward_mm': 0.0})
    assert response.status_code == 200
    assert response.get_json()['running'] is True
    # Give the worker a moment to write at least one frame.
    time.sleep(0.25)
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions[channel] is not None
    client.post('/stop')


def test_double_start_is_rejected(client):
    client.post('/start', json={'forward_mm': 0.0})
    response = client.post('/start', json={'forward_mm': 0.0})
    assert response.status_code == 400
    client.post('/stop')


def test_stop_cleanly_halts_the_walker(client):
    client.post('/start', json={'forward_mm': 0.0})
    time.sleep(0.1)
    response = client.post('/stop')
    assert response.status_code == 200
    body = response.get_json()
    assert body['running'] is False


def test_release_latches_and_blocks_restart(client, bus):
    client.post('/release')
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions[channel] is None
    response = client.post('/start', json={'forward_mm': 0.0})
    assert response.status_code == 400
    assert 'released' in response.get_json()['error']


def test_heartbeat_timeout_stops_the_walker(bus, monkeypatch):
    # Tighten the heartbeat timeout so this test doesn't wait seconds.
    monkeypatch.setattr(walktester, 'HEARTBEAT_TIMEOUT_SECONDS', 0.1)
    app = walktester.create_app(bus)
    client = app.test_client()
    client.post('/start', json={'forward_mm': 0.0})
    # Don't send any heartbeat. Worker should stop itself.
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        state = client.get('/state').get_json()
        if not state['running']:
            break
        time.sleep(0.05)
    assert state['running'] is False
    assert state['fault'] == 'heartbeat_timeout'


def test_heartbeat_extends_deadline_so_walker_keeps_going(bus, monkeypatch):
    monkeypatch.setattr(walktester, 'HEARTBEAT_TIMEOUT_SECONDS', 0.2)
    app = walktester.create_app(bus)
    client = app.test_client()
    client.post('/start', json={'forward_mm': 0.0})
    # Ping heartbeat several times at 100ms intervals.
    for _ in range(5):
        time.sleep(0.1)
        client.post('/heartbeat')
    state = client.get('/state').get_json()
    # Still running — heartbeat prevented timeout.
    assert state['running'] is True
    assert state['fault'] is None
    client.post('/stop')


def test_fingerprint_matches_walklabs(client):
    from modes import _walklab_runner as runner
    body = client.get('/state').get_json()
    assert body['current_fingerprint'] == runner.fingerprint()


def test_shutdown_releases_all(bus):
    app = walktester.create_app(bus)
    walktester.release_all(app)
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions[channel] is None
