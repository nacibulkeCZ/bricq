"""Diagonal timing, cycle continuity, limits, and walktester integration."""
import math
from threading import Event

import pytest

import hardware
from modes import _walklab_planner as planner
from modes import walktester


@pytest.mark.parametrize('left,right', [(15, 15), (-15, -15), (10, 20), (0, 20), (50, 50)])
@pytest.mark.parametrize('speed', [0.5, 1.0, 2.3, 3.0])
def test_trot_loops_without_pose_jump(left, right, speed):
    plan = planner.trot_cycle(left, right, speed)
    ref = planner.reference_frame().legs
    assert plan.frames[0].legs == plan.frames[-1].legs == ref
    assert all(a.t < b.t for a, b in zip(plan.frames, plan.frames[1:]))
    assert plan.frames[-1].t == pytest.approx(2 * planner.TROT_HALF_SECONDS / speed)
    assert planner.preflight(plan)


def test_diagonal_contacts_and_paw_arc(monkeypatch):
    # Inspect exact toe targets before servo quantization.
    monkeypatch.setattr(planner, 'leg_command', lambda leg, x, z: (x, z))
    monkeypatch.setattr(planner, 'preflight', lambda plan: True)
    plan = planner.trot_cycle(10, 20)
    half_time = planner.TROT_HALF_SECONDS
    for frame in plan.frames:
        half = 0 if frame.t <= half_time else 1
        u = (frame.t - half * half_time) / half_time
        airborne = {leg for leg, (_, z) in frame.legs.items()
                    if z < planner.REF_TOE[leg][1] - 1e-8}
        assert airborne == (set(planner.TROT_PAIRS[half]) if 0 < u < 1 else set())
        arc = planner.quintic(2 * min(u, 1 - u))
        for leg, (x, z) in frame.legs.items():
            stride = 10 if leg in planner.LEFT_LEGS else 20
            if leg in planner.TROT_PAIRS[half]:
                # Swing pair: toe paws toward hip center (fronts +x, backs -x)
                # by `stride * arc` and lifts by `LIFT_HEIGHT_MM * arc` from REF.
                direction = planner.TROT_SWING_SIGN[leg]
                assert x == pytest.approx(planner.REF_TOE[leg][0] + direction * stride * arc)
                assert z == pytest.approx(planner.REF_TOE[leg][1] - planner.LIFT_HEIGHT_MM * arc)
            else:
                # Planted pair: stays exactly at REF, no hip-frame drift.
                assert (x, z) == planner.REF_TOE[leg]


def test_zero_stride_never_lifts():
    plan = planner.trot_cycle(0, 0)
    assert all(f.legs == planner.reference_frame().legs for f in plan.frames)


@pytest.mark.parametrize('stride', [math.inf, math.nan, True, '10'])
def test_bad_stride_rejected(stride):
    with pytest.raises(planner.PlanError):
        planner.trot_cycle(stride, 10)


def test_unreachable_trot_rejected():
    with pytest.raises(planner.PlanError):
        planner.trot_cycle(1000, 1000)


def test_gait_api_and_default():
    app = walktester.create_app(hardware.FakeServoBus())
    client = app.test_client()
    assert client.get('/state').json['gait'] == 'crawl'
    assert client.post('/start', json={'gait': 'pace'}).status_code == 400
    assert client.post('/control', json={'gait': 'trot'}).status_code == 400
    try:
        response = client.post('/start', json={'gait': 'trot'})
        assert response.status_code == 200
        assert response.json['gait'] == 'trot'
        assert client.post('/start', json={'gait': 'crawl'}).status_code == 400
    finally:
        client.post('/stop')


def test_worker_plays_trot_with_live_differential_inputs(monkeypatch):
    bus = hardware.FakeServoBus()
    walker = walktester.Walker(bus, clock=lambda: 0)
    walker._gait = 'trot'
    walker.update_inputs(forward_mm=10, turn_rate=0.5, speed=2)
    stop = Event()
    played = []

    def play(plan, stop_event):
        played.append(plan)
        for frame in plan.frames:
            walker._apply_frame(frame)
        stop_event.set()

    monkeypatch.setattr(walker, '_play', play)
    walker._walker_loop(stop)
    assert len(played) == 1
    assert played[0].name == 'trot_cycle[L+5.0 R+15.0 @2.0x]'
    assert walker.state()['fault'] is None
    assert all(value is not None for value in walker.state()['positions'].values())


def test_trot_heartbeat_and_release_prevent_further_motion():
    bus = hardware.FakeServoBus()
    walker = walktester.Walker(bus, clock=lambda: 3)
    walker._gait = 'trot'
    walker.update_inputs(forward_mm=10)
    walker._walker_loop(Event())
    assert walker.state()['fault'] == 'heartbeat_timeout'
    walker.release()
    walker._apply_frame(planner.reference_frame())
    assert all(value is None for value in walker.state()['positions'].values())
