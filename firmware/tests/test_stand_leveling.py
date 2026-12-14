"""Saved leg leveling, servo bounds, and walking reference integration."""
import json

import pytest

import hardware
from modes import stand
from modes import _walklab_planner as planner
from modes import _walklab_runner as runner


@pytest.fixture
def rig(tmp_path, monkeypatch):
    monkeypatch.setattr(hardware, 'CONFIG_PATH', tmp_path / 'calibration.json')
    monkeypatch.setattr(hardware, 'LEG_OFFSETS', {
        leg: {'thigh': 0, 'knee': 0} for leg in hardware.LEGS})
    monkeypatch.setattr(hardware, 'STAND_POSE', {'thigh': 27, 'knee': 15})
    bus = hardware.FakeServoBus()
    app = stand.create_app(bus, save=hardware.write_stand_pose,
                           save_offsets=hardware.write_leg_offsets)
    return app.test_client(), bus


def test_saved_leveling_applies_mirrored_offsets_and_survives_reload(rig):
    client, bus = rig
    hardware.CONFIG_PATH.write_text(json.dumps({'custom': 'preserve'}))
    assert client.post('/pose', json={}).status_code == 200
    before = dict(bus.positions)
    response = client.post('/offset', json={'leg': 'front-left', 'joint': 'knee', 'offset': 4})
    assert response.status_code == 200
    channel = hardware.LEGS['front-left']['knee']
    assert bus.positions[channel] == -19
    assert all(value == bus.positions[ch] for ch, value in before.items() if ch != channel)
    saved = json.loads(hardware.CONFIG_PATH.read_text())
    assert saved['custom'] == 'preserve'
    assert saved['stand_pose'] == {'thigh': 27, 'knee': 15}
    assert saved['leg_offsets']['front-left']['knee'] == 4
    hardware.LEG_OFFSETS['front-left']['knee'] = 0
    hardware._apply_config()
    new_client = stand.create_app(hardware.FakeServoBus()).test_client()
    assert new_client.get('/state').json['offsets']['front-left']['knee'] == 4


def test_offset_does_not_engage_on_startup_or_after_release(rig):
    client, bus = rig
    payload = {'leg': 'front-right', 'joint': 'thigh', 'offset': 3}
    assert client.post('/offset', json=payload).status_code == 200
    assert bus.calls == []
    client.post('/pose', json={})
    assert bus.positions[hardware.LEGS['front-right']['thigh']] == 30
    client.post('/release')
    bus.calls.clear()
    payload['offset'] = 5
    assert client.post('/offset', json=payload).status_code == 200
    assert bus.calls == []
    assert not client.get('/state').json['engaged']


@pytest.mark.parametrize('value', [21, -21, True, None, '4', float('nan')])
def test_invalid_offset_is_rejected_without_writes(rig, value):
    client, bus = rig
    before = client.get('/state').json
    assert client.post('/offset', json={'leg': 'front-left', 'joint': 'knee', 'offset': value}).status_code == 400
    assert client.get('/state').json == before
    assert bus.calls == []
    assert not hardware.CONFIG_PATH.exists()


def test_combined_trim_bounds_reject_entire_pose_before_any_write(rig):
    client, bus = rig
    hardware.SERVO_TRIMS[hardware.LEGS['front-right']['thigh']] = 10
    client.post('/offset', json={'leg': 'front-right', 'joint': 'thigh', 'offset': 5})
    before = client.get('/state').json
    assert client.post('/pose', json={'thigh': 80}).status_code == 400
    assert client.get('/state').json == before
    assert bus.calls == []


def test_failed_save_preserves_previous_offsets_and_hardware(rig):
    _, bus = rig

    def fail(_):
        raise OSError('disk full')

    client = stand.create_app(bus, save_offsets=fail).test_client()
    client.post('/pose', json={})
    before = client.get('/state').json
    bus.calls.clear()
    response = client.post('/offset', json={'leg': 'back-left', 'joint': 'knee', 'offset': 3})
    assert response.status_code == 400
    assert 'disk full' in response.json['error']
    assert client.get('/state').json == before
    assert bus.calls == []


def test_walking_uses_fitted_pose_and_invalidates_old_fingerprint(rig):
    client, _ = rig
    old_fingerprint = runner.fingerprint()
    original_plan = planner.trot_cycle(10, 10)
    client.post('/offset', json={'leg': 'front-left', 'joint': 'knee', 'offset': 4})
    assert runner.fingerprint() != old_fingerprint
    fitted = planner.trot_cycle(10, 10)
    for original, adjusted in zip(original_plan.frames, fitted.frames):
        for leg in hardware.LEGS:
            assert adjusted.legs[leg].thigh_deg == original.legs[leg].thigh_deg
            assert adjusted.legs[leg].knee_deg == original.legs[leg].knee_deg + (4 if leg == 'front-left' else 0)
    ref = fitted.frames[0]
    assert ref.legs['front-left'].knee_deg == 19
    x, z = planner.reconstruct_hip_toe('front-left', ref.legs['front-left'])
    assert (x, z) == pytest.approx(planner.REF_TOE['front-left'])


def test_bad_saved_offset_ignored(rig):
    hardware.CONFIG_PATH.write_text(json.dumps({'leg_offsets': {
        'front-left': {'thigh': True, 'knee': 100},
        'back-left': {'thigh': 3, 'knee': -4}}}))
    hardware._apply_config()
    assert hardware.LEG_OFFSETS['front-left'] == {'thigh': 0, 'knee': 0}
    assert hardware.LEG_OFFSETS['back-left'] == {'thigh': 3, 'knee': -4}


def test_trot_rejects_trim_clipping_from_valid_stand_offset(rig):
    client, bus = rig
    hardware.SERVO_TRIMS[hardware.LEGS['front-left']['knee']] = -19
    assert client.post('/offset', json={'leg': 'front-left', 'joint': 'knee', 'offset': 20}).status_code == 200
    assert client.post('/pose', json={}).status_code == 200
    bus.calls.clear()
    with pytest.raises(planner.PlanError, match='signed \\+ trim'):
        planner.trot_cycle(50, 50, lift_mm=20)
    assert bus.calls == []


@pytest.mark.parametrize('leg,trim', [('front-left', -20), ('front-right', 20)])
def test_preflight_checks_signed_trimmed_commands(rig, leg, trim):
    hardware.SERVO_TRIMS[hardware.LEGS[leg]['knee']] = trim
    plan = planner.Plan('trim-boundary', 20, [
        planner.Frame(0, {leg: planner.LegCommand(0, 71)})])
    with pytest.raises(planner.PlanError, match='preflight.*signed \\+ trim'):
        planner.preflight(plan)
    boundary = planner.Plan('exact-limit', 20, [
        planner.Frame(0, {leg: planner.LegCommand(0, 70)})])
    assert planner.preflight(boundary)
