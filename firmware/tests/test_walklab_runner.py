"""Tests for the walklab runner: state machine, fingerprint, release latch,
heartbeat timeout, no bus writes after release."""
import time

import pytest

import hardware
from modes import _walklab_planner as planner
from modes import _walklab_runner as runner


class FakeClock:
    """Deterministic clock. Caller advances it explicitly."""
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now

    def advance(self, dt):
        self.now += dt


@pytest.fixture
def bus():
    return hardware.FakeServoBus()


@pytest.fixture
def small_plan():
    return planner.reference_hold(seconds=0.1, hz=20)


def test_fingerprint_is_stable_under_identical_config():
    assert runner.fingerprint() == runner.fingerprint()


def test_fingerprint_shifts_when_stand_pose_changes(monkeypatch):
    before = runner.fingerprint()
    monkeypatch.setitem(hardware.STAND_POSE, 'thigh',
                        hardware.STAND_POSE['thigh'] + 1)
    after = runner.fingerprint()
    assert before != after


def test_fingerprint_shifts_when_ref_toe_changes(monkeypatch):
    before = runner.fingerprint()
    monkeypatch.setitem(planner.REF_TOE, 'front-left', (-40.0, 130.0))
    after = runner.fingerprint()
    assert before != after


def test_preview_sets_state_and_returns_plan_id(bus, small_plan):
    r = runner.Runner(bus)
    plan_id = r.preview(small_plan)
    state = r.state()
    assert state['state'] == 'previewed'
    assert state['plan_id'] == plan_id
    assert state['plan_fingerprint'] == runner.fingerprint()


def test_arm_rejects_mismatched_plan_id(bus, small_plan):
    r = runner.Runner(bus)
    r.preview(small_plan)
    with pytest.raises(planner.PlanError, match='does not match'):
        r.arm('deadbeefdeadbeef')


def test_arm_rejects_when_fingerprint_drifts(bus, small_plan, monkeypatch):
    r = runner.Runner(bus)
    plan_id = r.preview(small_plan)
    # Mutate the config AFTER preview so the fingerprint no longer matches.
    monkeypatch.setitem(hardware.STAND_POSE, 'thigh',
                        hardware.STAND_POSE['thigh'] + 1)
    with pytest.raises(planner.PlanError, match='fingerprint'):
        r.arm(plan_id)


def test_arm_transitions_to_armed_state(bus, small_plan):
    r = runner.Runner(bus)
    plan_id = r.preview(small_plan)
    r.arm(plan_id)
    assert r.state()['armed'] is True
    assert r.state()['state'] == 'armed'


def test_run_requires_armed_state(bus, small_plan):
    r = runner.Runner(bus)
    r.preview(small_plan)
    with pytest.raises(planner.PlanError, match='ARMED'):
        r.run()


def test_run_writes_frames_to_bus(bus, small_plan):
    r = runner.Runner(bus)
    plan_id = r.preview(small_plan)
    r.arm(plan_id)
    r.run()
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and r.state()['running']:
        time.sleep(0.02)
    state = r.state()
    assert state['running'] is False
    assert state['frames_written'] > 0
    # Every wired channel should have been written.
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions[channel] is not None


def test_run_applies_leg_signs_to_commands(bus, small_plan):
    # reference_hold writes STAND_POSE on every leg; left-side channels must
    # receive the sign-flipped command.
    r = runner.Runner(bus)
    plan_id = r.preview(small_plan)
    r.arm(plan_id)
    r.run()
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and r.state()['running']:
        time.sleep(0.02)
    fr = hardware.LEGS['front-right']
    fl = hardware.LEGS['front-left']
    assert bus.positions[fr['thigh']] == hardware.STAND_POSE['thigh']       # FR unflipped
    assert bus.positions[fl['thigh']] == -hardware.STAND_POSE['thigh']      # FL flipped


def test_release_is_latched_and_blocks_further_writes(bus, small_plan):
    r = runner.Runner(bus)
    plan_id = r.preview(small_plan)
    r.arm(plan_id)
    r.release()
    assert r.state()['released'] is True
    # Every servo must be released.
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions[channel] is None
    # No further preview / arm / run allowed.
    with pytest.raises(planner.PlanError, match='released'):
        r.preview(small_plan)
    with pytest.raises(planner.PlanError, match='released'):
        r.arm(plan_id)
    with pytest.raises(planner.PlanError, match='released'):
        r.run()


def test_release_wipes_bus_writes_from_concurrent_run(bus, small_plan):
    """Release mid-run: once released, no new set_angle calls are made."""
    r = runner.Runner(bus)
    plan_id = r.preview(small_plan)
    r.arm(plan_id)
    r.run()
    # Give the worker a moment to start, then release.
    time.sleep(0.03)
    r.release()
    # After release, position snapshot is cleared; any further calls the
    # worker might attempt are no-ops.
    time.sleep(0.2)
    for channel in (0, 2, 4, 6, 9, 11, 13, 15):
        assert bus.positions[channel] is None


def test_stop_without_running_is_a_noop(bus):
    r = runner.Runner(bus)
    r.stop()  # should not raise
    assert r.state()['running'] is False


def test_out_of_range_plan_is_rejected_at_build_or_preview(bus, monkeypatch):
    # Shrink ANGLE_RANGE so even the reference plan commands fall outside.
    # leg_command inside the planner enforces the range at construction, so
    # the factory call itself raises PlanError — equally valid: a PlanError
    # here means no frame with a bad command can reach preview() at all.
    monkeypatch.setattr(hardware, 'ANGLE_RANGE', (-5, 5))
    r = runner.Runner(bus)
    with pytest.raises(planner.PlanError):
        plan = planner.reference_hold(seconds=0.1, hz=20)
        r.preview(plan)


def test_heartbeat_timeout_stops_the_worker(bus, small_plan, monkeypatch):
    # Use a tiny heartbeat so we don't have to wait.
    r = runner.Runner(bus)
    plan = planner.reference_hold(seconds=2.0, hz=20)
    plan_id = r.preview(plan)
    r.arm(plan_id)
    r.run(heartbeat_seconds=0.05)
    deadline = time.monotonic() + 2.0
    while time.monotonic() < deadline and r.state()['running']:
        time.sleep(0.02)
    state = r.state()
    assert state['running'] is False
    assert state['stop_reason'] == 'heartbeat_timeout'


def test_heartbeat_extends_deadline_so_run_completes(bus):
    r = runner.Runner(bus)
    plan = planner.reference_hold(seconds=0.3, hz=20)
    plan_id = r.preview(plan)
    r.arm(plan_id)
    r.run(heartbeat_seconds=0.15)
    # Ping heartbeat every 50ms; plan should complete without timeout.
    for _ in range(8):
        time.sleep(0.05)
        r.heartbeat()
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline and r.state()['running']:
        time.sleep(0.02)
    state = r.state()
    assert state['stop_reason'] != 'heartbeat_timeout'


def test_csv_log_lists_every_frame_leg(bus, small_plan):
    r = runner.Runner(bus)
    r.preview(small_plan)
    rows = list(r.csv_log())
    # Header + one row per (frame, leg).
    expected = 1 + len(small_plan.frames) * 4
    assert len(rows) == expected
