"""Walklab motion planning: body pose, foot anchors, trajectories, polygon,
preflight.

Coordinate system
-----------------
Body frame: x forward, y right, z down. Origin at body geometric center.
Each hip has a position (hx, hy) in body frame. Each leg's hip frame shares
the same axis orientation as the body frame, translated to the hip origin.
IK operates in the hip's sagittal (x, z) plane — the 2-DOF knee doesn't move
the foot in y.

Stance convention ("thighs inward")
-----------------------------------
`REF_TOE[leg]` is where the toe sits in its own hip frame when the robot is
standing at `hardware.STAND_POSE`. For the inward stance the operator picked,
each toe sits on the body-center side of its hip in fore-aft:

    front hips: toe_x < 0  (toe behind front hip, toward body center)
    back  hips: toe_x > 0  (toe in front of back hip, toward body center)

The IK branch per leg is chosen so the knee bulges forward in body frame for
all four legs — which matches the operator-observed "front knees outward,
back knees inward" description (both equate to knees forward of body-center).

Motion as deltas from stand
---------------------------
Every planner frame is computed as a servo-command *delta* from
`hardware.STAND_POSE`, converted through the ideal belt transmission, and
added to the baked stand command. Absolute servo→joint mapping is unknown
(calibration not done in v1), but relative motion is well-defined from the
transmission model alone. Per-leg `SERVO_FLIP` captures any mounting
mirrorings not already handled by `hardware.LEG_SIGNS` — default +1 for
every joint, flipped one entry at a time if hardware shows a leg moving the
wrong way.

CoM is a configured estimate with an explicit uncertainty radius. Every
support-polygon margin check adds the uncertainty to the required margin.
"""
import math
from dataclasses import dataclass
from typing import Dict, List, Tuple

import hardware
from modes import _walklab_kinematics as kin
from modes import _walklab_transmission as tx


# ---------- Geometry (mm) ----------

# Body-frame hip positions. Placeholder symmetric rectangle until measured.
HIP_X_HALF = 60.0
HIP_Y_HALF = 50.0

HIPS = {
    'front-left':  (+HIP_X_HALF, -HIP_Y_HALF),
    'front-right': (+HIP_X_HALF, +HIP_Y_HALF),
    'back-left':   (-HIP_X_HALF, -HIP_Y_HALF),
    'back-right':  (-HIP_X_HALF, +HIP_Y_HALF),
}

# Reference toe position in each leg's hip frame (mm). x forward, z down.
INWARD_TOE_X = 30.0
STAND_HEIGHT = 130.0

REF_TOE = {
    'front-left':  (-INWARD_TOE_X, STAND_HEIGHT),
    'front-right': (-INWARD_TOE_X, STAND_HEIGHT),
    'back-left':   (+INWARD_TOE_X, STAND_HEIGHT),
    'back-right':  (+INWARD_TOE_X, STAND_HEIGHT),
}

# Which IK branch keeps the knee forward in body frame for the inward stance.
# Derived by hand from REF_TOE and the hip position — do not change without
# re-deriving: wrong branch flips the knee bend and the leg hits itself.
IK_BRANCH = {
    'front-left':  kin.BRANCH_KNEE_BACKWARD,
    'front-right': kin.BRANCH_KNEE_BACKWARD,
    'back-left':   kin.BRANCH_KNEE_FORWARD,
    'back-right':  kin.BRANCH_KNEE_FORWARD,
}

# Per-leg per-joint mounting flip. Hardware bring-up: all four thighs moved
# opposite the planner's forward-positive convention, so every thigh entry is
# -1. Knees still default +1 until unloaded_line shows otherwise per leg.
SERVO_FLIP = {
    'front-left':  {'thigh': -1, 'knee': +1},
    'front-right': {'thigh': -1, 'knee': +1},
    'back-left':   {'thigh': -1, 'knee': +1},
    'back-right':  {'thigh': -1, 'knee': +1},
}


# ---------- CoM / stability ----------

# Estimated body CoM in body frame (mm). Battery + link masses would give a
# measured number; v1 assumes geometric center with an explicit uncertainty.
BODY_COM_XY = (0.0, 0.0)
COM_UNCERTAINTY_MM = 30.0

# Required clearance from CoM projection to the nearest support-polygon edge.
# Checked margin = MIN_POLYGON_MARGIN_MM + COM_UNCERTAINTY_MM.
MIN_POLYGON_MARGIN_MM = 10.0


# ---------- Trajectory defaults ----------

HZ = 20                    # frames per second
LIFT_HEIGHT_MM = 15.0
SETTLE_SECONDS = 0.25
TRANSFER_SECONDS = 0.60    # body shift before a lift
LIFT_SECONDS = 0.30
ADVANCE_SECONDS = 0.40
LOWER_SECONDS = 0.30

# Counterclockwise walk order (per brief §4): RL → FL → RR → FR
CRAWL_ORDER = ('back-left', 'front-left', 'back-right', 'front-right')


# ---------- Errors ----------

class PlanError(ValueError):
    """Any planner-level rejection. Carries leg/frame/quantity for diagnosis."""


# ---------- Data types ----------

@dataclass(frozen=True)
class LegCommand:
    """One leg's logical servo command (body-frame, pre-LEG_SIGNS flip)."""
    thigh_deg: int
    knee_deg: int


@dataclass(frozen=True)
class Frame:
    """One time slice: logical servo commands for every leg."""
    t: float
    legs: Dict[str, LegCommand]


@dataclass(frozen=True)
class Plan:
    """A time-ordered sequence of frames at `hz` frames per second."""
    name: str
    hz: int
    frames: List[Frame]


# ---------- Kinematics glue ----------

def reference_joint_angles(leg):
    """IK on REF_TOE[leg] with the pre-selected branch. (h_ref, k_ref) in radians."""
    x, z = REF_TOE[leg]
    return kin.ik(x, z, branch=IK_BRANCH[leg])


def leg_command(leg, toe_x, toe_z):
    """Convert a hip-frame toe target into the logical servo command for `leg`.

    The command is STAND_POSE plus a delta derived from the joint-angle delta
    (target IK minus reference IK) passed through the ideal belt transmission
    and the per-leg SERVO_FLIP. Hardware.LEG_SIGNS is applied later at the
    bus-write boundary, not here. Raises PlanError if the target is
    unreachable or the resulting servo command would leave ANGLE_RANGE.
    """
    try:
        h, k = kin.ik(toe_x, toe_z, branch=IK_BRANCH[leg])
        h_ref, k_ref = reference_joint_angles(leg)
    except kin.KinematicsError as e:
        raise PlanError('%s: toe (%.2f, %.2f) IK failed — %s' % (leg, toe_x, toe_z, e))
    dh, dk = h - h_ref, k - k_ref
    du, dv = tx.servos_from_joints(dh, dk)
    du *= SERVO_FLIP[leg]['thigh']
    dv *= SERVO_FLIP[leg]['knee']
    thigh_cmd = int(round(hardware.STAND_POSE['thigh'] + math.degrees(du)))
    knee_cmd = int(round(hardware.STAND_POSE['knee'] + math.degrees(dv)))
    lo, hi = hardware.ANGLE_RANGE
    for joint, value in (('thigh', thigh_cmd), ('knee', knee_cmd)):
        if not lo <= value <= hi:
            raise PlanError(
                '%s %s command %d° outside ANGLE_RANGE %s' % (leg, joint, value, (lo, hi)))
    return LegCommand(thigh_cmd, knee_cmd)


def reference_frame(t=0.0):
    """A frame holding every leg at its REF_TOE."""
    legs = {}
    for leg in HIPS:
        x, z = REF_TOE[leg]
        legs[leg] = leg_command(leg, x, z)
    return Frame(t=t, legs=legs)


def reconstruct_hip_toe(leg, cmd):
    """Invert leg_command: logical servo cmd (degrees) → hip-frame toe (x, z) in mm.

    Round-trips through SERVO_FLIP, the belt transmission, reference joint
    angles, and FK. The int rounding inside leg_command means the result can
    deviate from the originally requested toe by up to ~1–2 mm; tests use
    tolerant comparisons."""
    du = math.radians(cmd.thigh_deg - hardware.STAND_POSE['thigh']) / SERVO_FLIP[leg]['thigh']
    dv = math.radians(cmd.knee_deg - hardware.STAND_POSE['knee']) / SERVO_FLIP[leg]['knee']
    dh, dk = tx.joints_from_servos(du, dv)
    h_ref, k_ref = reference_joint_angles(leg)
    return kin.fk(h_ref + dh, k_ref + dk)


# ---------- Easing ----------

def quintic(t):
    """Normalized-time quintic s-curve: s(0)=0, s(1)=1, zero velocity and
    acceleration at both endpoints. Brief §4."""
    if t <= 0.0:
        return 0.0
    if t >= 1.0:
        return 1.0
    return 10 * t ** 3 - 15 * t ** 4 + 6 * t ** 5


def _ease(a, b, t):
    """Linearly interpolate from a to b using the quintic s-curve in t∈[0,1]."""
    return a + (b - a) * quintic(t)


# ---------- Hip ↔ body transforms ----------

def body_to_hip_toe(leg, world_foot_x, body_dx=0.0):
    """Hip-frame toe x for a leg given the world-frame foot x and the body's
    current x offset from its starting position. Body y assumed 0 for v1.

    Convention: world_foot_x is measured from the body's starting origin, not
    the current body position. body_dx is how far the body has translated
    forward. The hip is at HIPS[leg].x in current body frame, which is at
    (HIPS[leg].x + body_dx) in world frame. So the toe in hip frame x is
    world_foot_x − HIPS[leg].x − body_dx.
    """
    return world_foot_x - HIPS[leg][0] - body_dx


# ---------- Support polygon ----------

def _signed_edge_distance(a, b, p):
    """Signed perpendicular distance from point p to the directed edge a→b.
    Positive = p is to the left of a→b when looking along the edge direction."""
    ax, ay = a
    bx, by = b
    px, py = p
    ex, ey = bx - ax, by - ay
    length = math.hypot(ex, ey)
    if length == 0:
        raise PlanError('Degenerate support edge (zero length) at %s' % (a,))
    return ((bx - ax) * (py - ay) - (by - ay) * (px - ax)) / length


def polygon_margin(planted_feet, com_xy):
    """Signed minimum distance from CoM projection to any polygon edge.

    `planted_feet` is a dict {leg_name: (x, y)} in body frame of exactly 3 or
    4 contact points. Negative return = CoM outside the polygon = unstable.

    The polygon is traversed counterclockwise (via a convex-hull ordering) so
    the signed distance is positive on the interior side of every edge.
    """
    if len(planted_feet) < 3:
        raise PlanError(
            'Support polygon needs ≥3 feet, got %d' % len(planted_feet))
    pts = list(planted_feet.values())
    cx = sum(x for x, _ in pts) / len(pts)
    cy = sum(y for _, y in pts) / len(pts)
    pts.sort(key=lambda p: math.atan2(p[1] - cy, p[0] - cx))
    distances = []
    for i, a in enumerate(pts):
        b = pts[(i + 1) % len(pts)]
        distances.append(_signed_edge_distance(a, b, com_xy))
    return min(distances)


def stability_required_margin():
    """How much margin the polygon must have to be considered stable."""
    return MIN_POLYGON_MARGIN_MM + COM_UNCERTAINTY_MM


# ---------- Body-shift solver ----------

def find_feasible_body_x(swing_leg, planted_world_feet, body_dx=0.0, step_mm=1.0):
    """Return the body-X offset (mm from start) that maximizes the support-
    polygon margin when `swing_leg` is airborne and the three remaining feet
    stay planted at their world positions.

    Searches integer-ish steps around the current body_dx, within ±50 mm, and
    picks the first position whose margin exceeds `stability_required_margin()`.
    Raises PlanError if no feasible position exists in the search window.
    """
    com_x0, com_y0 = BODY_COM_XY
    best = None
    best_margin = -math.inf
    required = stability_required_margin()
    for candidate in [body_dx + step_mm * k for k in range(-50, 51)]:
        planted = {}
        for leg, world_xy in planted_world_feet.items():
            if leg == swing_leg:
                continue
            fx_hip = world_xy[0] - HIPS[leg][0] - candidate
            # Body-frame foot position is (hip_x + fx_hip, hip_y).
            planted[leg] = (HIPS[leg][0] + fx_hip, HIPS[leg][1])
        try:
            margin = polygon_margin(planted, (com_x0, com_y0))
        except PlanError:
            continue
        if margin > best_margin:
            best, best_margin = candidate, margin
        if margin >= required and best is not None and best == candidate:
            return candidate
    if best is None or best_margin < required:
        raise PlanError(
            'No feasible body_x for swing %s: best margin %.2fmm, need %.2fmm'
            % (swing_leg, best_margin, required))
    return best


# ---------- Trajectory builders ----------

def _frames(hz, duration, make_leg_commands):
    """Build a list of Frame objects at the given hz and duration. The caller
    passes `make_leg_commands(t_seconds) -> dict[str, LegCommand]`."""
    n = max(1, int(round(duration * hz)))
    dt = 1.0 / hz
    return [Frame(t=i * dt, legs=make_leg_commands(i * dt)) for i in range(n + 1)]


def _world_rest_feet():
    """World positions of the four feet when the robot stands at REF_TOE."""
    return {leg: (HIPS[leg][0] + REF_TOE[leg][0], HIPS[leg][1])
            for leg in HIPS}


def _commands_at(body_dx, world_feet, lifted_leg=None, lifted_z=0.0):
    """Build a frame's commands given a body offset, world-frame foot
    positions, and optionally a lifted leg with its vertical offset."""
    legs = {}
    for leg, (wx, _wy) in world_feet.items():
        hip_x = wx - HIPS[leg][0] - body_dx
        hip_z = REF_TOE[leg][1] + (-lifted_z if leg == lifted_leg else 0.0)
        legs[leg] = leg_command(leg, hip_x, hip_z)
    return legs


def reference_hold(seconds=1.0, hz=HZ):
    """Hold the stand pose for `seconds`."""
    world_feet = _world_rest_feet()

    def at(t):
        return _commands_at(body_dx=0.0, world_feet=world_feet)

    return Plan('reference_hold', hz, _frames(hz, seconds, at))


def unloaded_line(leg, length_mm=20.0, seconds=1.5, hz=HZ):
    """Drive one toe along a horizontal (x-direction) line of ±length_mm/2
    about REF_TOE, with the body supported externally (no stability check).

    Sweep path: REF → +half → REF → −half → REF. Starts and ends at the
    reference toe so the leg returns to the stand pose, and every endpoint
    aligns with the baked crouch (no step discontinuity at t=0). Other legs
    stay at REF_TOE throughout."""
    world_feet = _world_rest_feet()
    half = length_mm / 2.0
    ref_x = REF_TOE[leg][0]
    quarter = seconds / 4.0 if seconds > 0 else 1.0

    def at(t):
        if t < quarter:
            toe_x = _ease(ref_x, ref_x + half, t / quarter)
        elif t < 2 * quarter:
            toe_x = _ease(ref_x + half, ref_x, (t - quarter) / quarter)
        elif t < 3 * quarter:
            toe_x = _ease(ref_x, ref_x - half, (t - 2 * quarter) / quarter)
        else:
            toe_x = _ease(ref_x - half, ref_x, (t - 3 * quarter) / quarter)
        legs = {}
        for other in HIPS:
            if other == leg:
                legs[other] = leg_command(other, toe_x, REF_TOE[other][1])
            else:
                legs[other] = leg_command(other, *REF_TOE[other])
        return legs

    return Plan('unloaded_line[%s]' % leg, hz, _frames(hz, seconds, at))


def body_shift(forward_mm=10.0, seconds=TRANSFER_SECONDS, hz=HZ):
    """Translate the body forward by `forward_mm` with all four feet planted
    at their world rest positions, then return. The four toes trace opposite
    motions in each hip frame."""
    world_feet = _world_rest_feet()

    def at(t):
        progress = t / seconds if seconds > 0 else 1.0
        if progress < 0.5:
            dx = _ease(0.0, forward_mm, progress * 2)
        else:
            dx = _ease(forward_mm, 0.0, (progress - 0.5) * 2)
        return _commands_at(body_dx=dx, world_feet=world_feet)

    return Plan('body_shift[%.1fmm]' % forward_mm, hz, _frames(hz, seconds, at))


def lift_and_replace(leg, lift_mm=LIFT_HEIGHT_MM, hz=HZ):
    """Shift body to recenter CoM, lift one foot, hold, replace at the same
    spot, recenter body. Four-foot stance before and after; three-foot during
    the hold."""
    world_feet = _world_rest_feet()
    body_target = find_feasible_body_x(leg, world_feet, body_dx=0.0)
    hold = SETTLE_SECONDS

    def transfer_out(t):
        dx = _ease(0.0, body_target, t / TRANSFER_SECONDS) if TRANSFER_SECONDS > 0 else body_target
        return _commands_at(body_dx=dx, world_feet=world_feet)

    def lift_up(t):
        z = _ease(0.0, lift_mm, t / LIFT_SECONDS) if LIFT_SECONDS > 0 else lift_mm
        return _commands_at(body_dx=body_target, world_feet=world_feet,
                            lifted_leg=leg, lifted_z=z)

    def hold_up(_t):
        return _commands_at(body_dx=body_target, world_feet=world_feet,
                            lifted_leg=leg, lifted_z=lift_mm)

    def lower(t):
        z = _ease(lift_mm, 0.0, t / LOWER_SECONDS) if LOWER_SECONDS > 0 else 0.0
        return _commands_at(body_dx=body_target, world_feet=world_feet,
                            lifted_leg=leg, lifted_z=z)

    def transfer_back(t):
        dx = _ease(body_target, 0.0, t / TRANSFER_SECONDS) if TRANSFER_SECONDS > 0 else 0.0
        return _commands_at(body_dx=dx, world_feet=world_feet)

    frames = []
    offset = 0.0
    for duration, maker in (
        (TRANSFER_SECONDS, transfer_out),
        (LIFT_SECONDS, lift_up),
        (hold, hold_up),
        (LOWER_SECONDS, lower),
        (TRANSFER_SECONDS, transfer_back),
    ):
        local = _frames(hz, duration, maker)
        for f in local:
            frames.append(Frame(t=offset + f.t, legs=f.legs))
        offset += duration
    return Plan('lift_and_replace[%s]' % leg, hz, frames)


def single_placement(leg, forward_mm=20.0, hz=HZ):
    """Advance one foot by forward_mm. Body shifts to recenter CoM before the
    lift; foot swings forward while airborne; foot lands and body stays put."""
    world_feet = _world_rest_feet()
    body_target = find_feasible_body_x(leg, world_feet, body_dx=0.0)

    def transfer_out(t):
        dx = _ease(0.0, body_target, t / TRANSFER_SECONDS) if TRANSFER_SECONDS > 0 else body_target
        return _commands_at(body_dx=dx, world_feet=world_feet)

    def lift_and_advance(t):
        p = t / (LIFT_SECONDS + ADVANCE_SECONDS + LOWER_SECONDS) if (LIFT_SECONDS + ADVANCE_SECONDS + LOWER_SECONDS) > 0 else 1.0
        # Height profile: up over LIFT, flat over ADVANCE, down over LOWER.
        if t < LIFT_SECONDS:
            z = _ease(0.0, LIFT_HEIGHT_MM, t / LIFT_SECONDS)
        elif t < LIFT_SECONDS + ADVANCE_SECONDS:
            z = LIFT_HEIGHT_MM
        else:
            z = _ease(LIFT_HEIGHT_MM, 0.0, (t - LIFT_SECONDS - ADVANCE_SECONDS) / LOWER_SECONDS)
        # Horizontal: hold at start position during lift, advance during
        # ADVANCE_SECONDS, hold at end position during lower.
        start_wx = world_feet[leg][0]
        end_wx = start_wx + forward_mm
        if t < LIFT_SECONDS:
            wx = start_wx
        elif t < LIFT_SECONDS + ADVANCE_SECONDS:
            wx = _ease(start_wx, end_wx, (t - LIFT_SECONDS) / ADVANCE_SECONDS)
        else:
            wx = end_wx
        moving_feet = dict(world_feet)
        moving_feet[leg] = (wx, world_feet[leg][1])
        return _commands_at(body_dx=body_target, world_feet=moving_feet,
                            lifted_leg=leg, lifted_z=z)

    frames = []
    offset = 0.0
    phases = (
        (TRANSFER_SECONDS, transfer_out),
        (LIFT_SECONDS + ADVANCE_SECONDS + LOWER_SECONDS, lift_and_advance),
        (SETTLE_SECONDS, lambda _t: _commands_at(
            body_dx=body_target,
            world_feet={**world_feet, leg: (world_feet[leg][0] + forward_mm, world_feet[leg][1])})),
    )
    for duration, maker in phases:
        local = _frames(hz, duration, maker)
        for f in local:
            frames.append(Frame(t=offset + f.t, legs=f.legs))
        offset += duration
    return Plan('single_placement[%s+%.1fmm]' % (leg, forward_mm), hz, frames)


def one_cycle(forward_mm=20.0, hz=HZ):
    """Advance each foot by forward_mm in CRAWL_ORDER, then translate the
    whole body forward by forward_mm. End relative stance matches the start."""
    world_feet = dict(_world_rest_feet())
    frames = []
    offset = 0.0
    body_dx = 0.0
    for leg in CRAWL_ORDER:
        body_target = find_feasible_body_x(leg, world_feet, body_dx=body_dx)

        def transfer(t, src=body_dx, dst=body_target, feet=dict(world_feet)):
            dx = _ease(src, dst, t / TRANSFER_SECONDS) if TRANSFER_SECONDS > 0 else dst
            return _commands_at(body_dx=dx, world_feet=feet)

        def step(t, swing=leg, feet=dict(world_feet), dst_x=world_feet[leg][0] + forward_mm, hold_dx=body_target):
            if t < LIFT_SECONDS:
                z = _ease(0.0, LIFT_HEIGHT_MM, t / LIFT_SECONDS)
            elif t < LIFT_SECONDS + ADVANCE_SECONDS:
                z = LIFT_HEIGHT_MM
            else:
                z = _ease(LIFT_HEIGHT_MM, 0.0, (t - LIFT_SECONDS - ADVANCE_SECONDS) / LOWER_SECONDS)
            start_wx = feet[swing][0]
            if t < LIFT_SECONDS:
                wx = start_wx
            elif t < LIFT_SECONDS + ADVANCE_SECONDS:
                wx = _ease(start_wx, dst_x, (t - LIFT_SECONDS) / ADVANCE_SECONDS)
            else:
                wx = dst_x
            moving = dict(feet)
            moving[swing] = (wx, feet[swing][1])
            return _commands_at(body_dx=hold_dx, world_feet=moving,
                                lifted_leg=swing, lifted_z=z)

        for duration, maker in (
            (TRANSFER_SECONDS, transfer),
            (LIFT_SECONDS + ADVANCE_SECONDS + LOWER_SECONDS, step),
        ):
            local = _frames(hz, duration, maker)
            for f in local:
                frames.append(Frame(t=offset + f.t, legs=f.legs))
            offset += duration
        world_feet[leg] = (world_feet[leg][0] + forward_mm, world_feet[leg][1])
        body_dx = body_target

    # Final body translation to the new neutral: all four feet at +forward_mm
    # from original world_x, body should also be +forward_mm so the relative
    # stance matches the start exactly.
    def final_shift(t, src=body_dx, dst=forward_mm, feet=dict(world_feet)):
        dx = _ease(src, dst, t / TRANSFER_SECONDS) if TRANSFER_SECONDS > 0 else dst
        return _commands_at(body_dx=dx, world_feet=feet)

    local = _frames(hz, TRANSFER_SECONDS, final_shift)
    for f in local:
        frames.append(Frame(t=offset + f.t, legs=f.legs))

    return Plan('one_cycle[+%.1fmm]' % forward_mm, hz, frames)


# ---------- Preflight ----------

def preflight(plan):
    """Walk every frame and re-verify every leg's command is within
    ANGLE_RANGE. Cheap safety net — trajectory builders already raise on IK
    failure, but a servo command that round-tripped to just outside the range
    will be caught here before anything is written to the bus."""
    lo, hi = hardware.ANGLE_RANGE
    for idx, frame in enumerate(plan.frames):
        for leg, cmd in frame.legs.items():
            for joint, value in (('thigh', cmd.thigh_deg), ('knee', cmd.knee_deg)):
                if not lo <= value <= hi:
                    raise PlanError(
                        'preflight: plan %s frame %d %s %s=%d outside %s'
                        % (plan.name, idx, leg, joint, value, (lo, hi)))
    return True
