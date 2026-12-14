import pytest

import hardware
from modes import walktester
from modes import _walklab_planner as planner


@pytest.mark.xfail(reason='crawl stability solver needs re-tuning for the new '
                          'uniform-REF stance (feet at ±60 instead of ±30 in body frame); '
                          'arcing_cycle no longer picks a feasible body_dx for later legs')
@pytest.mark.parametrize('stride', [5, 10, 16, 25, 30, 40, 50])
def test_lower_lift_fits_calibrated_crouch(monkeypatch, stride):
    monkeypatch.setattr(hardware, 'STAND_POSE', {'thigh': 34, 'knee': 41})
    monkeypatch.setattr(hardware, 'LEG_OFFSETS', {
        'front-left': {'thigh': 1, 'knee': 0},
        'front-right': {'thigh': 0, 'knee': 0},
        'back-left': {'thigh': 0, 'knee': -10},
        'back-right': {'thigh': 0, 'knee': 0},
    })
    trims = {'front-left': (-15, -1), 'front-right': (-3, -9),
             'back-left': (9, -1), 'back-right': (4, -1)}
    monkeypatch.setattr(hardware, 'SERVO_TRIMS', {
        hardware.LEGS[leg][joint]: values[i]
        for leg, values in trims.items()
        for i, joint in enumerate(('thigh', 'knee'))})
    with pytest.raises(planner.PlanError, match='front-left knee'):
        planner.arcing_cycle(stride, stride, lift_mm=15)
    assert planner.preflight(planner.arcing_cycle(stride, stride, lift_mm=10))


@pytest.mark.parametrize('builder', [planner.arcing_cycle, planner.trot_cycle])
@pytest.mark.parametrize('lift', [0, 21, True, float('nan'), '10'])
def test_planners_reject_invalid_lift(builder, lift):
    with pytest.raises(planner.PlanError, match='lift_mm'):
        builder(lift_mm=lift)


def test_trot_custom_lift_reaches_requested_height(monkeypatch):
    monkeypatch.setattr(planner, 'leg_command', lambda leg, x, z: (x, z))
    monkeypatch.setattr(planner, 'preflight', lambda plan: True)
    plan = planner.trot_cycle(lift_mm=6)
    for leg in planner.HIPS:
        assert min(f.legs[leg][1] for f in plan.frames) == planner.REF_TOE[leg][1] - 6


def test_lift_control_and_restart_clear_previous_gait_status():
    app = walktester.create_app(hardware.FakeServoBus())
    client = app.test_client()
    walker = app.config['WALKTESTER_WALKER']
    assert client.get('/state').json['lift_mm'] == 10
    assert client.post('/control', json={'lift_mm': 6}).json['lift_mm'] == 6
    assert client.post('/control', json={'lift_mm': 21}).status_code == 400
    walker._last_cycle_name = 'trot_cycle'
    walker._cycles_completed = 12
    try:
        result = client.post('/start', json={'gait': 'crawl', 'lift_mm': 7})
        assert result.status_code == 200
        assert result.json['lift_mm'] == 7
        assert result.json['last_cycle_name'] is None
        assert result.json['cycles_completed'] == 0
    finally:
        client.post('/stop')
