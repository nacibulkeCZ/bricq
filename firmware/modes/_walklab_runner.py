"""Walklab motion runner: single worker, monotonic clock, fault latching.

Responsibilities
----------------
- Own exactly one motion worker thread and one bus-write path.
- Walk through a validated Plan frame-by-frame at the plan's `hz`. Never skip
  ahead on overrun — log the delay and keep going in order.
- Bind each run to an immutable plan ID + a profile fingerprint snapshotted at
  preview time. Any change invalidates the arming.
- Enforce an explicit state machine: IDLE → PREVIEWED → ARMED → RUNNING →
  HOLDING (idle after stop) → ARMED (can re-run) or RELEASED (terminal,
  latched against any further writes until the process restarts).
- Heartbeat: if the operator sets a heartbeat requirement on /run and misses
  the deadline, the runner stops and holds the last pose.
- Release is always allowed, immediate, and latched: no bus writes can happen
  after a release for the remainder of the process lifetime.
"""
import hashlib
import json
import math
import time
from dataclasses import dataclass, field
from enum import Enum
from threading import Event, Lock, Thread
from typing import Callable, Dict, List, Optional, Tuple

import hardware
from modes import _walklab_kinematics as kin
from modes import _walklab_planner as planner
from modes import _walklab_transmission as tx


DEFAULT_OVERRUN_WARN_SECONDS = 0.05  # one frame at HZ=20
MAX_OVERRUNS_LOGGED = 200  # keep the last N so a slow Pi can't balloon memory


class State(Enum):
    IDLE = 'idle'
    PREVIEWED = 'previewed'
    ARMED = 'armed'
    RUNNING = 'running'
    HOLDING = 'holding'
    RELEASED = 'released'


@dataclass
class RunLog:
    """Diagnostics captured during one /run invocation."""
    started_at: float = 0.0
    ended_at: float = 0.0
    frames_written: int = 0
    overruns: List[Tuple[int, float, float]] = field(default_factory=list)
    stop_reason: str = ''
    heartbeat_timeout_at: Optional[float] = None


def fingerprint():
    """Hash of every tunable that affects walklab motion. Any change to
    calibration, trims, link lengths, belt, stance, or servo-flip invalidates
    an armed plan — the operator must re-preview before re-arming."""
    payload = {
        'stand_pose': dict(hardware.STAND_POSE),
        'leg_offsets': {k: dict(v) for k, v in hardware.LEG_OFFSETS.items()},
        'leg_signs': dict(hardware.LEG_SIGNS),
        'legs': {k: dict(v) for k, v in hardware.LEGS.items()},
        'servo_trims': dict(hardware.SERVO_TRIMS),
        'angle_range': list(hardware.ANGLE_RANGE),
        'ref_toe': {k: list(v) for k, v in planner.REF_TOE.items()},
        'hips': {k: list(v) for k, v in planner.HIPS.items()},
        'ik_branch': {k: v for k, v in planner.IK_BRANCH.items()},
        'servo_flip': {k: dict(v) for k, v in planner.SERVO_FLIP.items()},
        'l1_l2': [kin.L1, kin.L2],
        'belt': [tx.BELT_RATIO, tx.BELT_SIGN],
    }
    encoded = json.dumps(payload, sort_keys=True).encode('utf-8')
    return hashlib.sha256(encoded).hexdigest()[:16]


class Runner:
    def __init__(self, bus, clock=time.monotonic):
        self._bus = bus
        self._clock = clock
        self._lock = Lock()
        self._state = State.IDLE
        self._plan: Optional[planner.Plan] = None
        self._plan_id: Optional[str] = None
        self._plan_fingerprint: Optional[str] = None
        self._thread: Optional[Thread] = None
        self._stop: Optional[Event] = None
        self._last_frame: Optional[planner.Frame] = None
        self._heartbeat_deadline: Optional[float] = None
        self._heartbeat_required: Optional[float] = None
        self._run_log = RunLog()
        self._released = False  # latched; blocks all bus writes once True
        self._fault: Optional[str] = None
        self._positions: Dict[int, Optional[int]] = {}
        for channels in (hardware.resolve_leg(name) for name in hardware.LEG_SIGNS):
            self._positions[channels['thigh']] = None
            self._positions[channels['knee']] = None

    # ----- introspection -----

    def state(self):
        with self._lock:
            return {
                'state': self._state.value,
                'plan': self._plan.name if self._plan else None,
                'plan_id': self._plan_id,
                'plan_fingerprint': self._plan_fingerprint,
                'current_fingerprint': fingerprint(),
                'armed': self._state is State.ARMED,
                'running': self._state is State.RUNNING,
                'released': self._released,
                'fault': self._fault,
                'last_frame_t': self._last_frame.t if self._last_frame else None,
                'frames_written': self._run_log.frames_written,
                'overruns': list(self._run_log.overruns),
                'stop_reason': self._run_log.stop_reason,
                'positions': dict(self._positions),
            }

    # ----- preview / arm / run / stop / release -----

    def preview(self, plan):
        """Validate `plan` and register it as the previewed plan. Returns the
        plan ID bound to the current profile fingerprint. Any change to the
        profile invalidates the ID and a re-preview is required."""
        if self._released:
            raise planner.PlanError('Runner released; restart required.')
        planner.preflight(plan)
        fp = fingerprint()
        plan_id = hashlib.sha256(
            (plan.name + '|' + fp + '|' + str(len(plan.frames))).encode()
        ).hexdigest()[:16]
        with self._lock:
            if self._state is State.RUNNING:
                raise planner.PlanError('Cannot preview while running.')
            self._plan = plan
            self._plan_id = plan_id
            self._plan_fingerprint = fp
            if self._state is State.IDLE or self._state is State.HOLDING:
                self._state = State.PREVIEWED
            elif self._state is State.ARMED:
                # New preview resets the armed binding; operator must re-arm.
                self._state = State.PREVIEWED
        return plan_id

    def arm(self, plan_id):
        """Bind the runner to a previewed plan. Fails if the plan_id doesn't
        match the last preview or the fingerprint has drifted since."""
        if self._released:
            raise planner.PlanError('Runner released; restart required.')
        with self._lock:
            if self._state is State.RUNNING:
                raise planner.PlanError('Cannot arm while running.')
            if self._plan is None or self._plan_id != plan_id:
                raise planner.PlanError(
                    'Plan ID %s does not match previewed plan.' % plan_id)
            if self._plan_fingerprint != fingerprint():
                raise planner.PlanError(
                    'Profile fingerprint changed since preview; re-preview required.')
            self._state = State.ARMED

    def run(self, heartbeat_seconds=None):
        """Start the motion worker. Must be in ARMED. If heartbeat_seconds is
        set, the operator must call `heartbeat()` at least that often or the
        runner will stop and hold."""
        if self._released:
            raise planner.PlanError('Runner released; restart required.')
        with self._lock:
            if self._state is not State.ARMED:
                raise planner.PlanError(
                    'Run requires ARMED state (got %s).' % self._state.value)
            if self._thread is not None and self._thread.is_alive():
                raise planner.PlanError('Worker already running.')
            self._state = State.RUNNING
            self._stop = Event()
            self._run_log = RunLog(started_at=self._clock())
            self._heartbeat_required = heartbeat_seconds
            self._heartbeat_deadline = (
                self._clock() + heartbeat_seconds if heartbeat_seconds else None)
            plan = self._plan
            stop_event = self._stop
        self._thread = Thread(target=self._worker, args=(plan, stop_event), daemon=True)
        self._thread.start()

    def heartbeat(self):
        if self._released:
            return
        with self._lock:
            if self._heartbeat_required is not None:
                self._heartbeat_deadline = self._clock() + self._heartbeat_required

    def stop(self, reason='operator'):
        thread, stop_event = None, None
        with self._lock:
            if self._state is State.RUNNING and self._stop is not None:
                self._stop.set()
                self._run_log.stop_reason = reason
                stop_event = self._stop
                thread = self._thread
        if thread is not None:
            thread.join(timeout=2.0)
        with self._lock:
            if self._state is State.RUNNING:
                self._state = State.HOLDING
            self._run_log.ended_at = self._clock()

    def release(self):
        """Terminal latch: cancel motion, release every servo, block future
        writes for the lifetime of this process."""
        with self._lock:
            self._released = True
            if self._stop is not None:
                self._stop.set()
            thread = self._thread
        if thread is not None:
            thread.join(timeout=2.0)
        # Direct bus calls bypass the write path (which is also blocked, but
        # the release itself is what takes torque off the joints).
        for channels in (hardware.resolve_leg(name) for name in hardware.LEG_SIGNS):
            self._bus.release(channels['thigh'])
            self._bus.release(channels['knee'])
            self._positions[channels['thigh']] = None
            self._positions[channels['knee']] = None
        with self._lock:
            self._state = State.RELEASED

    # ----- worker -----

    def _worker(self, plan, stop_event):
        try:
            start = self._clock()
            for idx, frame in enumerate(plan.frames):
                target = start + frame.t
                while True:
                    now = self._clock()
                    if stop_event.is_set():
                        break
                    if self._heartbeat_deadline is not None and now > self._heartbeat_deadline:
                        self._run_log.heartbeat_timeout_at = now
                        self._run_log.stop_reason = 'heartbeat_timeout'
                        stop_event.set()
                        break
                    remaining = target - now
                    if remaining <= 0:
                        break
                    stop_event.wait(min(remaining, 0.05))
                if stop_event.is_set():
                    break
                actual = self._clock() - start
                if actual - frame.t > DEFAULT_OVERRUN_WARN_SECONDS:
                    self._run_log.overruns.append((idx, frame.t, actual))
                    if len(self._run_log.overruns) > MAX_OVERRUNS_LOGGED:
                        del self._run_log.overruns[:-MAX_OVERRUNS_LOGGED]
                self._write_frame(frame)
                self._last_frame = frame
                self._run_log.frames_written += 1
        except Exception as error:
            with self._lock:
                self._fault = '%s: %s' % (type(error).__name__, error)
                self._state = State.HOLDING
                self._run_log.stop_reason = 'fault'
        finally:
            with self._lock:
                if self._state is State.RUNNING:
                    self._state = State.HOLDING
                self._run_log.ended_at = self._clock()

    def _write_frame(self, frame):
        """Apply one Frame to the bus. LEG_SIGNS flip happens here (not in the
        planner). Latched against writes if the runner has been released."""
        if self._released:
            return
        for leg, cmd in frame.legs.items():
            sign = hardware.LEG_SIGNS[leg]
            channels = hardware.resolve_leg(leg)
            thigh = sign * cmd.thigh_deg
            knee = sign * cmd.knee_deg
            self._bus.set_angle(channels['thigh'], thigh)
            self._bus.set_angle(channels['knee'], knee)
            self._positions[channels['thigh']] = thigh
            self._positions[channels['knee']] = knee
        self._last_frame = frame

    # ----- csv export -----

    def csv_log(self):
        """Yield CSV rows describing the last run: frame index, scheduled time,
        leg, thigh command, knee command. No actual-vs-requested yet (side view
        deferred)."""
        yield 'frame,t,leg,thigh_deg,knee_deg\n'
        if self._plan is None:
            return
        for idx, frame in enumerate(self._plan.frames):
            for leg, cmd in frame.legs.items():
                yield '%d,%.4f,%s,%d,%d\n' % (idx, frame.t, leg, cmd.thigh_deg, cmd.knee_deg)
