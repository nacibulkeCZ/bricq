"""Route-level tests for the walktest Flask app, using a FakeServoBus."""
import math

import pytest

import hardware
from modes import walktest


@pytest.fixture
def bus():
    return hardware.FakeServoBus()


@pytest.fixture
def client(bus):
    app = walktest.create_app(bus)
    return app.test_client()


def test_startup_applies_stand_pose_to_every_leg(bus):
    walktest.create_app(bus)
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


def test_state_reports_crawl_phasing_by_default(client):
    body = client.get('/state').get_json()
    assert body['gait'] == 'crawl'
    offsets = {entry['leg']: entry['offset_deg'] for entry in body['legs']}
    # Offsets spaced a quarter cycle apart. Note the actual *swing order* is
    # BL → FR → BR → FL (because `local = (phase + offset) % 2π` means a
    # larger offset puts the leg further ahead in its own cycle, so smaller
    # offsets reach the swing window first).
    assert offsets['back-left'] == 0
    assert offsets['front-left'] == 90
    assert offsets['back-right'] == 180
    assert offsets['front-right'] == 270


def test_state_reports_trot_phasing_after_switch(client):
    client.post('/walk/gait', json={'gait': 'trot'})
    body = client.get('/state').get_json()
    assert body['gait'] == 'trot'
    offsets = {entry['leg']: entry['offset_deg'] for entry in body['legs']}
    assert offsets['front-left'] == 0
    assert offsets['back-right'] == 0
    assert offsets['front-right'] == 180
    assert offsets['back-left'] == 180


def test_state_lists_available_gaits(client):
    body = client.get('/state').get_json()
    assert 'crawl' in body['gaits']
    assert 'trot' in body['gaits']


def test_walk_gait_rejects_unknown(client):
    response = client.post('/walk/gait', json={'gait': 'gallop'})
    assert response.status_code == 400


def test_state_reports_stand_pose_constants(client):
    body = client.get('/state').get_json()
    assert body['stand_pose'] == hardware.STAND_POSE


def test_trot_diagonal_pairs_share_phase_and_are_sign_flipped():
    stride = 20
    for phase in (0.0, math.pi / 3, math.pi, 1.7 * math.pi):
        fl_thigh, fl_knee = walktest.leg_angles('front-left', phase, stride, 'trot')
        br_thigh, br_knee = walktest.leg_angles('back-right', phase, stride, 'trot')
        fr_thigh, fr_knee = walktest.leg_angles('front-right', phase, stride, 'trot')
        bl_thigh, bl_knee = walktest.leg_angles('back-left', phase, stride, 'trot')
        # Front-left (sign=-1) and back-right (sign=+1) share gait phase
        # but are sign-flipped — the mirrored servo convention cancels the
        # body-frame "same motion" into opposite servo commands.
        assert fl_thigh == -br_thigh
        assert fl_knee == -br_knee
        # Front-right and back-left are the other diagonal pair.
        assert fr_thigh == -bl_thigh
        assert fr_knee == -bl_knee


# Front-left has offset=0, so its local phase == global phase. For a given
# swing_fraction f, FL's stance window is [2πf, 2π); its edge (freshly planted,
# thigh_osc at +stride) is phase=2πf, and its symmetric midpoint (thigh_osc=0
# when push=0) is phase=π(1+f).
_TROT_SWING_FRAC = walktest.GAITS['trot']['swing_fraction']
_FL_STANCE_EDGE_PHASE = 2 * math.pi * _TROT_SWING_FRAC
_FL_STANCE_MID_PHASE = math.pi * (1 + _TROT_SWING_FRAC)


def test_knee_extends_at_stance_extremes_to_keep_foot_planted():
    # With compensation on, the knee angle drops below the stand pose at the
    # stance extremes so the foot stays on the ground instead of arcing up.
    # Use push=0 to isolate compensation from the push-bias shift.
    stride = 20
    comp = 0.5
    base_knee = -hardware.stand_pose_for('front-left')['knee']
    _, mid = walktest.leg_angles(
        'front-left', _FL_STANCE_MID_PHASE, stride, 'trot', comp, 0.0)
    assert mid == base_knee
    _, edge = walktest.leg_angles(
        'front-left', _FL_STANCE_EDGE_PHASE, stride, 'trot', comp, 0.0)
    # Knee extended → stand-pose knee value shifted toward zero. Direction of
    # the shift depends on the sign of base_knee (which flips with STAND_POSE),
    # so test "moved toward zero" regardless of which side of zero we're on.
    assert abs(edge) < abs(base_knee)


def test_zero_compensation_restores_flat_stance():
    # With compensation=0 the knee stays at the base all through stance.
    base_knee = -hardware.stand_pose_for('front-left')['knee']
    _, knee = walktest.leg_angles(
        'front-left', _FL_STANCE_EDGE_PHASE, 20, 'trot', 0.0, 0.0)
    assert knee == base_knee


def test_push_shifts_thigh_center_backward():
    # Push=+1 shifts the thigh oscillation center a full stride backward, so
    # the whole sweep sits in the push-dominant region (nothing in front of
    # the crouch). Verify the stance midpoint: with push=0 it sits at the
    # crouch; with push=+1 it sits one stride behind. Front-right has sign=+1
    # so the body-frame shift maps directly to the servo command.
    # Front-right has offset=π, so its stance midpoint sits half a cycle
    # earlier than front-left's (a full cycle apart would wrap around, so
    # subtracting π gets the equivalent phase inside [0, 2π)).
    fr_stance_mid_phase = (_FL_STANCE_MID_PHASE - math.pi) % (2 * math.pi)
    stride = 20
    base_thigh = hardware.stand_pose_for('front-right')['thigh']
    thigh_neutral, _ = walktest.leg_angles(
        'front-right', fr_stance_mid_phase, stride, 'trot', 0.0, 0.0)
    assert thigh_neutral == base_thigh
    thigh_pushed, _ = walktest.leg_angles(
        'front-right', fr_stance_mid_phase, stride, 'trot', 0.0, 1.0)
    assert thigh_pushed == base_thigh + stride


def test_leg_angles_are_clamped_to_servo_range():
    # Extreme stride would push knee past 90°; clamp protects the servo.
    _, knee = walktest.leg_angles('front-right', 0.0, 1000, 'trot')
    lo, hi = hardware.ANGLE_RANGE
    assert lo <= knee <= hi


def test_state_reports_compensation_and_range(client):
    body = client.get('/state').get_json()
    assert body['compensation'] == walktest.COMPENSATION
    assert body['compensation_range'] == list(walktest.COMPENSATION_RANGE)


def test_compensation_change_inside_range_updates_state(client):
    response = client.post('/walk/compensation', json={'compensation': 0.7})
    assert response.status_code == 200
    assert response.get_json()['compensation'] == 0.7


def test_compensation_change_outside_range_rejected(client):
    response = client.post('/walk/compensation', json={'compensation': 5})
    assert response.status_code == 400


def test_state_reports_push_and_range(client):
    body = client.get('/state').get_json()
    assert body['push'] == walktest.PUSH
    assert body['push_range'] == list(walktest.PUSH_RANGE)


def test_push_change_inside_range_updates_state(client):
    response = client.post('/walk/push', json={'push': 0.75})
    assert response.status_code == 200
    assert response.get_json()['push'] == 0.75


def test_push_change_outside_range_rejected(client):
    response = client.post('/walk/push', json={'push': 2})
    assert response.status_code == 400


def test_crawl_has_exactly_one_leg_airborne_at_any_phase():
    # Statically-stable crawl invariant: at any instant at most one leg is in
    # the swing (airborne) portion of its gait cycle. Check the phase window
    # directly — knee value is no longer a reliable airborne indicator because
    # stance compensation also moves the knee.
    swing_end = 2 * math.pi * walktest.GAITS['crawl']['swing_fraction']
    offsets = walktest.GAITS['crawl']['offsets']
    for phase in [i * math.pi / 32 for i in range(64)]:
        airborne = sum(
            1 for offset in offsets.values()
            if (phase + offset) % (2 * math.pi) < swing_end
        )
        assert airborne <= 1, 'crawl should never lift more than one leg at a time'


def test_walk_start_launches_walker_and_state_reflects_running(client):
    response = client.post('/walk/start', json={'stride': 10})
    assert response.status_code == 200
    body = response.get_json()
    assert body['walking'] is True
    client.post('/walk/stop')


def test_walk_stop_returns_to_stand_pose(client, bus):
    client.post('/walk/start', json={'stride': 10})
    response = client.post('/walk/stop')
    assert response.status_code == 200
    assert response.get_json()['walking'] is False
    # After stopping, the right-side stand pose is back.
    assert bus.positions[0] == hardware.STAND_POSE['thigh']
    assert bus.positions[2] == hardware.STAND_POSE['knee']


def test_stand_endpoint_stops_walker_and_holds_pose(client, bus):
    client.post('/walk/start', json={'stride': 10})
    response = client.post('/stand')
    assert response.status_code == 200
    body = response.get_json()
    assert body['walking'] is False
    assert bus.positions[0] == hardware.STAND_POSE['thigh']
    assert bus.positions[2] == hardware.STAND_POSE['knee']


def test_stride_change_outside_range_rejected(client):
    response = client.post('/walk/stride', json={'stride': 100})
    assert response.status_code == 400


def test_stride_change_inside_range_updates_state(client):
    response = client.post('/walk/stride', json={'stride': 20})
    assert response.status_code == 200
    assert response.get_json()['stride'] == 20


def test_widened_stride_range_accepts_values_above_old_cap(client):
    # Range widened to 75 so you can get real back-reach for push-off.
    response = client.post('/walk/stride', json={'stride': 60})
    assert response.status_code == 200
    assert response.get_json()['stride'] == 60


def test_period_change_outside_range_rejected(client):
    response = client.post('/walk/period', json={'period': 10})
    assert response.status_code == 400


def test_period_change_inside_range_updates_state(client):
    response = client.post('/walk/period', json={'period': 0.8})
    assert response.status_code == 200
    assert response.get_json()['period'] == 0.8


def test_state_reports_period_and_period_range(client):
    body = client.get('/state').get_json()
    assert body['period'] == walktest.PERIOD_SECONDS
    assert body['period_range'] == list(walktest.PERIOD_RANGE)
    assert body['step_only'] is False


def test_walk_start_without_period_leaves_default(client):
    response = client.post('/walk/start', json={'stride': 10})
    assert response.status_code == 200
    assert response.get_json()['period'] == walktest.PERIOD_SECONDS
    client.post('/walk/stop')


def test_walk_start_with_period_overrides_default(client):
    response = client.post('/walk/start', json={'stride': 10, 'period': 0.6})
    assert response.status_code == 200
    assert response.get_json()['period'] == 0.6
    client.post('/walk/stop')


def test_walk_step_rejected_while_walking(client):
    client.post('/walk/start', json={'stride': 10})
    response = client.post('/walk/step')
    assert response.status_code == 400
    client.post('/walk/stop')


def test_walk_step_completes_one_cycle_and_returns_to_stand(client, bus):
    # Use a short period so the test runs quickly.
    response = client.post('/walk/step', json={'stride': 10, 'period': 0.4})
    assert response.status_code == 200
    body = response.get_json()
    assert body['step_only'] is True
    # Wait for the walker thread to finish the one-period cycle + a bit of slack.
    import time
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline:
        state = client.get('/state').get_json()
        if not state['walking']:
            break
        time.sleep(0.05)
    assert state['walking'] is False
    # Right-side stand pose is back after the step completes.
    assert bus.positions[0] == hardware.STAND_POSE['thigh']
    assert bus.positions[2] == hardware.STAND_POSE['knee']


def test_release_stops_walker_and_frees_every_channel(client, bus):
    client.post('/walk/start', json={'stride': 10})
    response = client.post('/release')
    assert response.status_code == 200
    assert response.get_json()['walking'] is False
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions[channel] is None


def test_health_reports_walktest_mode(client):
    body = client.get('/health').get_json()
    assert body['mode'] == 'walktest'
    assert body['armed'] is True


def test_index_returns_html(client):
    response = client.get('/')
    assert response.status_code == 200
    assert b'<!doctype html>' in response.data.lower() or b'<!DOCTYPE html>' in response.data


def test_shutdown_releases_all(bus):
    app = walktest.create_app(bus)
    walktest.release_all(app)
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions[channel] is None
