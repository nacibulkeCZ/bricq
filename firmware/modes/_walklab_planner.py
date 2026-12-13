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

# Which IK branch matches the operator's observed stance ("front knees outward,
# back knees inward" — both knees forward in body frame, i.e. knee_x > hip_x
# per leg). For a toe at REF_TOE, the KNEE_BACKWARD solution puts the knee
# forward of the thigh line on ALL four legs for this geometry — not the
# KNEE_FORWARD solution. Don't change without re-deriving from REF_TOE + HIPS:
# the wrong branch commands motion in the opposite assembly and saturates the
# knee servo several times faster than necessary.
IK_BRANCH = {
    'front-left':  kin.BRANCH_KNEE_BACKWARD,
    'front-right': kin.BRANCH_KNEE_BACKWARD,
    'back-left':   kin.BRANCH_KNEE_BACKWARD,
    'back-right':  kin.BRANCH_KNEE_BACKWARD,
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

# Per-leg trot stride multiplier. Scales each leg's commanded swing distance
# so a leg that visibly under-swings (loose belt, weaker servo, binding) can
# be boosted to match its peers. Scaled stride still goes through IK and
# preflight — infeasible scales cause the plan to be rejected and the walker
# holds the stand pose until you lower the forward slider.
TROT_STRIDE_SCALE = {
    'front-left':  1.0,
    'front-right': 1.0,
    'back-left':   1.0,
    'back-right':  1.0,
}

# Swing direction per leg in body-frame x. Chosen so every leg sweeps toward
# (and past) its hip x=0 line — that's the direction with the biggest thigh
# arc for a given toe displacement. Fronts have REF behind their hip (x<0),
# so forward (+1) is the across-hip direction. Backs have REF ahead of their
# hip (x>0), so backward (-1) crosses the hip. Without this, backs barely
# rotate the thigh even at max stride (REF already forward of hip = small
# arc to reach further forward).
TROT_SWING_SIGN = {
    'front-left':  +1,
    'front-right': +1,
    'back-left':   -1,
    'back-right':  -1,
}


# ---------- CoM / stability ----------

# Estimated body CoM in body frame (mm). Balance point is 15 mm toward the
# back legs. The intuitive sign (-15) made tipping worse at 10mm, so using
# +15 — likely because the planner's +x axis maps to the robot's physical
# backward direction (inherited from the global thigh-SERVO_FLIP=-1 setup).
BODY_COM_XY = (15.0, 0.0)
COM_UNCERTAINTY_MM = 5.0

# Required clearance from CoM projection to the nearest support-polygon edge.
# Checked margin = MIN_POLYGON_MARGIN_MM + COM_UNCERTAINTY_MM. Combined 10 mm
# is a rough "visible lean before tip" threshold on this geometry. Bump up if
# the robot sways or tips during lift/replace trials.
MIN_POLYGON_MARGIN_MM = 5.0


# ---------- Trajectory defaults ----------

HZ = 20                    # frames per second
LIFT_HEIGHT_MM = 15.0
LIFT_RANGE_MM = (1.0, 20.0)
SETTLE_SECONDS = 0.25
TRANSFER_SECONDS = 0.60    # body shift before a lift
LIFT_SECONDS = 0.30
ADVANCE_SECONDS = 0.40
LOWER_SECONDS = 0.30

# Walking-plan speed multiplier: durations above are divided by `speed`. 1.0 is
# default pace; 2.0 halves every phase. Sliders in the UI cover this range.
SPEED_RANGE = (0.5, 3.0)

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

# REF_TOE, IK_BRANCH, and HIPS are module-level constants, so their IK and the
# derived rest-pose world coordinates are also constants. Precompute once —
# otherwise every per-frame `leg_command` call re-runs the same four IKs, which
# adds up when a `one_cycle` preview builds hundreds of frames.
_REF_JOINTS = {leg: kin.ik(x, z, branch=IK_BRANCH[leg])
               for leg, (x, z) in REF_TOE.items()}
_WORLD_REST_FEET = {leg: (HIPS[leg][0] + REF_TOE[leg][0], HIPS[leg][1])
                    for leg in HIPS}


def reference_joint_angles(leg):
    """IK on REF_TOE[leg] with the pre-selected branch. (h_ref, k_ref) in radians."""
    return _REF_JOINTS[leg]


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
    base = hardware.stand_pose_for(leg)
    thigh_cmd = int(round(base['thigh'] + math.degrees(du)))
    knee_cmd = int(round(base['knee'] + math.degrees(dv)))
    for joint, value in (('thigh', thigh_cmd), ('knee', knee_cmd)):
        _validate_servo_command(leg, joint, value)
    return LegCommand(thigh_cmd, knee_cmd)


def _validate_servo_command(leg, joint, value):
    """Reject clipping at the bus boundary, including mirroring and trim."""
    lo, hi = hardware.ANGLE_RANGE
    channel = hardware.resolve_leg(leg)[joint]
    trimmed = hardware.LEG_SIGNS[leg] * value + hardware.SERVO_TRIMS.get(channel, 0)
    if not lo <= value <= hi or not lo <= trimmed <= hi:
        raise PlanError(
            '%s %s command %g (signed + trim %g) outside ANGLE_RANGE %s'
            % (leg, joint, value, trimmed, (lo, hi)))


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
    base = hardware.stand_pose_for(leg)
    du = math.radians(cmd.thigh_deg - base['thigh']) / SERVO_FLIP[leg]['thigh']
    dv = math.radians(cmd.knee_deg - base['knee']) / SERVO_FLIP[leg]['knee']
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


def _stitch_phases(hz, phases):
    """Concatenate (duration, make_leg_commands) phases into one time-ordered
    frame list. Each phase builds frames from 0..duration; the stitcher offsets
    them so they line up end-to-end."""
    frames = []
    offset = 0.0
    for duration, maker in phases:
        for f in _frames(hz, duration, maker):
            frames.append(Frame(t=offset + f.t, legs=f.legs))
        offset += duration
    return frames


def _world_rest_feet():
    """World positions of the four feet when the robot stands at REF_TOE."""
    return dict(_WORLD_REST_FEET)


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


_SWING_SECONDS = LIFT_SECONDS + ADVANCE_SECONDS + LOWER_SECONDS


def _clamp_speed(speed):
    lo, hi = SPEED_RANGE
    if not isinstance(speed, (int, float)) or not lo <= speed <= hi:
        raise PlanError('speed must be between %g and %g' % (lo, hi))
    return float(speed)


def _swing_profile(t, start_wx, end_wx, lift_mm=LIFT_HEIGHT_MM,
                   lift_s=LIFT_SECONDS, advance_s=ADVANCE_SECONDS,
                   lower_s=LOWER_SECONDS):
    """Height + horizontal-position profile for one foot in flight.

    Three phases totalling lift_s + advance_s + lower_s:
      * 0..lift_s              — lift up to `lift_mm`, foot stays at start_wx
      * lift_s..+advance_s     — hold at `lift_mm`, foot advances to end_wx
      * ..+lower_s             — lower back to ground, foot stays at end_wx
    """
    if t < lift_s:
        z = _ease(0.0, lift_mm, t / lift_s) if lift_s > 0 else lift_mm
        wx = start_wx
    elif t < lift_s + advance_s:
        z = lift_mm
        wx = _ease(start_wx, end_wx, (t - lift_s) / advance_s) if advance_s > 0 else end_wx
    else:
        tail = (t - lift_s - advance_s) / lower_s if lower_s > 0 else 1.0
        z = _ease(lift_mm, 0.0, tail)
        wx = end_wx
    return z, wx


def _body_transfer(t, duration, src, dst, world_feet):
    """Smoothly translate the body from src to dst over `duration` with all
    four feet planted at `world_feet`."""
    dx = _ease(src, dst, t / duration) if duration > 0 else dst
    return _commands_at(body_dx=dx, world_feet=world_feet)


def lift_and_replace(leg, lift_mm=LIFT_HEIGHT_MM, hz=HZ, speed=1.0):
    """Shift body to recenter CoM, lift one foot, hold, replace at the same
    spot, recenter body. Four-foot stance before and after; three-foot during
    the hold. `speed` divides every phase duration."""
    speed = _clamp_speed(speed)
    transfer_s = TRANSFER_SECONDS / speed
    lift_s = LIFT_SECONDS / speed
    advance_s = ADVANCE_SECONDS / speed
    lower_s = LOWER_SECONDS / speed
    swing_s = lift_s + advance_s + lower_s
    world_feet = _world_rest_feet()
    body_target = find_feasible_body_x(leg, world_feet, body_dx=0.0)

    def swing(t, start=world_feet[leg][0]):
        z, _wx = _swing_profile(t, start, start, lift_mm=lift_mm,
                                lift_s=lift_s, advance_s=advance_s, lower_s=lower_s)
        return _commands_at(body_dx=body_target, world_feet=world_feet,
                            lifted_leg=leg, lifted_z=z)

    phases = (
        (transfer_s, lambda t: _body_transfer(t, transfer_s, 0.0, body_target, world_feet)),
        (swing_s, swing),
        (transfer_s, lambda t: _body_transfer(t, transfer_s, body_target, 0.0, world_feet)),
    )
    return Plan('lift_and_replace[%s @%.1fx]' % (leg, speed), hz, _stitch_phases(hz, phases))


def single_placement(leg, forward_mm=20.0, hz=HZ, speed=1.0):
    """Advance one foot by forward_mm. Body shifts to recenter CoM before the
    lift; foot swings forward while airborne; foot lands and body stays put.
    `speed` divides every phase duration."""
    speed = _clamp_speed(speed)
    transfer_s = TRANSFER_SECONDS / speed
    lift_s = LIFT_SECONDS / speed
    advance_s = ADVANCE_SECONDS / speed
    lower_s = LOWER_SECONDS / speed
    settle_s = SETTLE_SECONDS / speed
    swing_s = lift_s + advance_s + lower_s
    world_feet = _world_rest_feet()
    body_target = find_feasible_body_x(leg, world_feet, body_dx=0.0)
    start_wx = world_feet[leg][0]
    end_wx = start_wx + forward_mm

    def swing(t):
        z, wx = _swing_profile(t, start_wx, end_wx,
                               lift_s=lift_s, advance_s=advance_s, lower_s=lower_s)
        moving = dict(world_feet)
        moving[leg] = (wx, world_feet[leg][1])
        return _commands_at(body_dx=body_target, world_feet=moving,
                            lifted_leg=leg, lifted_z=z)

    settled_feet = {**world_feet, leg: (end_wx, world_feet[leg][1])}
    phases = (
        (transfer_s, lambda t: _body_transfer(t, transfer_s, 0.0, body_target, world_feet)),
        (swing_s, swing),
        (settle_s, lambda _t: _commands_at(body_dx=body_target, world_feet=settled_feet)),
    )
    return Plan('single_placement[%s+%.1fmm @%.1fx]' % (leg, forward_mm, speed), hz,
                _stitch_phases(hz, phases))


def one_cycle(forward_mm=20.0, hz=HZ, speed=1.0):
    """Advance each foot by forward_mm in CRAWL_ORDER, then translate the
    whole body forward by forward_mm. End relative stance matches the start.
    `speed` divides every phase duration."""
    speed = _clamp_speed(speed)
    transfer_s = TRANSFER_SECONDS / speed
    lift_s = LIFT_SECONDS / speed
    advance_s = ADVANCE_SECONDS / speed
    lower_s = LOWER_SECONDS / speed
    swing_s = lift_s + advance_s + lower_s
    world_feet = dict(_world_rest_feet())
    phases = []
    body_dx = 0.0
    for leg in CRAWL_ORDER:
        body_target = find_feasible_body_x(leg, world_feet, body_dx=body_dx)
        start_wx = world_feet[leg][0]
        end_wx = start_wx + forward_mm
        feet_snapshot = dict(world_feet)

        def transfer(t, src=body_dx, dst=body_target, feet=feet_snapshot, dur=transfer_s):
            return _body_transfer(t, dur, src, dst, feet)

        def swing(t, swing_leg=leg, feet=feet_snapshot, s_wx=start_wx, e_wx=end_wx, hold_dx=body_target):
            z, wx = _swing_profile(t, s_wx, e_wx,
                                   lift_s=lift_s, advance_s=advance_s, lower_s=lower_s)
            moving = dict(feet)
            moving[swing_leg] = (wx, feet[swing_leg][1])
            return _commands_at(body_dx=hold_dx, world_feet=moving,
                                lifted_leg=swing_leg, lifted_z=z)

        phases.append((transfer_s, transfer))
        phases.append((swing_s, swing))
        world_feet[leg] = (end_wx, world_feet[leg][1])
        body_dx = body_target

    final_feet = dict(world_feet)

    def final_shift(t, src=body_dx, dur=transfer_s):
        return _body_transfer(t, dur, src, forward_mm, final_feet)

    phases.append((transfer_s, final_shift))
    return Plan('one_cycle[+%.1fmm @%.1fx]' % (forward_mm, speed), hz, _stitch_phases(hz, phases))


# Left vs right side mapping — differential strides turn the robot.
LEFT_LEGS = ('front-left', 'back-left')
RIGHT_LEGS = ('front-right', 'back-right')


def _validate_lift(lift_mm):
    lo, hi = LIFT_RANGE_MM
    if (isinstance(lift_mm, bool) or not isinstance(lift_mm, (int, float))
            or not math.isfinite(lift_mm) or not lo <= lift_mm <= hi):
        raise PlanError('lift_mm must be between %g and %g' % (lo, hi))
    return float(lift_mm)


def arcing_cycle(stride_left_mm=15.0, stride_right_mm=15.0, speed=1.0, hz=HZ,
                 lift_mm=LIFT_HEIGHT_MM):
    """One crawl cycle with per-side strides. Left and right legs advance by
    different distances in world frame; the robot physically rotates between
    cycles (because the feet don't slip), but the planner does NOT track
    world-frame rotation — each cycle's final feet positions are computed in
    the current body frame as if the body just translated by the average
    stride. For continuous turning, call this repeatedly; the cumulative
    drift from reality grows over cycles and the planner's internal "where
    the feet are in world x" becomes approximate.

    Strides may be negative (reverse walking). Zero strides on both sides
    hold the stand pose (no swings, just a null cycle)."""
    lift_mm = _validate_lift(lift_mm)
    speed = _clamp_speed(speed)
    transfer_s = TRANSFER_SECONDS / speed
    lift_s = LIFT_SECONDS / speed
    advance_s = ADVANCE_SECONDS / speed
    lower_s = LOWER_SECONDS / speed
    swing_s = lift_s + advance_s + lower_s
    world_feet = dict(_world_rest_feet())
    phases = []
    body_dx = 0.0
    strides = {leg: stride_left_mm for leg in LEFT_LEGS}
    strides.update({leg: stride_right_mm for leg in RIGHT_LEGS})

    for leg in CRAWL_ORDER:
        body_target = find_feasible_body_x(leg, world_feet, body_dx=body_dx)
        start_wx = world_feet[leg][0]
        end_wx = start_wx + strides[leg]
        feet_snapshot = dict(world_feet)

        def transfer(t, src=body_dx, dst=body_target, feet=feet_snapshot, dur=transfer_s):
            return _body_transfer(t, dur, src, dst, feet)

        def swing(t, swing_leg=leg, feet=feet_snapshot, s_wx=start_wx, e_wx=end_wx, hold_dx=body_target):
            z, wx = _swing_profile(t, s_wx, e_wx,
                                   lift_mm=lift_mm,
                                   lift_s=lift_s, advance_s=advance_s, lower_s=lower_s)
            moving = dict(feet)
            moving[swing_leg] = (wx, feet[swing_leg][1])
            return _commands_at(body_dx=hold_dx, world_feet=moving,
                                lifted_leg=swing_leg, lifted_z=z)

        phases.append((transfer_s, transfer))
        phases.append((swing_s, swing))
        world_feet[leg] = (end_wx, world_feet[leg][1])
        body_dx = body_target

    # Average stride dictates the body's final X translation. Approximate —
    # see docstring. The robot's actual rotation is whatever friction allows.
    final_body_dx = (stride_left_mm + stride_right_mm) / 2.0
    final_feet = dict(world_feet)

    def final_shift(t, src=body_dx, dst=final_body_dx, dur=transfer_s):
        return _body_transfer(t, dur, src, dst, final_feet)

    phases.append((transfer_s, final_shift))
    return Plan(
        'arcing_cycle[L%+.1f R%+.1f @%.1fx]' % (stride_left_mm, stride_right_mm, speed),
        hz, _stitch_phases(hz, phases))


TROT_PAIRS = (('front-left', 'back-right'), ('front-right', 'back-left'))
TROT_HALF_SECONDS = 0.50


def trot_cycle(stride_left_mm=15.0, stride_right_mm=15.0, speed=1.0, hz=HZ,
               lift_mm=LIFT_HEIGHT_MM, stride_scale=None):
    """Experimental diagonal-pair trot, starting and ending at reference.

    Each half-cycle swings one diagonal pair forward in a paw arc that peaks
    `stride` mm ahead of REF and returns to REF. The other pair holds exactly
    at REF for that half — no hip-frame drift on planted legs. Differential
    strides approximate turning; a side whose stride is zero doesn't swing
    (the diagonal becomes a single-leg swing, with its partner still planted).

    This is a motion-visibility pattern, not a walking gait: no body
    translation is tracked and the planner makes no stability guarantee. The
    robot only physically advances if foot friction carries it.

    Quintic x and lift arcs share the same profile, so each swing foot moves
    along a diagonal in (x, z) toward its peak and back. Half-cycle endpoints
    are sampled exactly even when speed makes a half shorter than an integer
    frame count.
    """
    speed = _clamp_speed(speed)
    lift_mm = _validate_lift(lift_mm)
    for stride in (stride_left_mm, stride_right_mm):
        if isinstance(stride, bool) or not isinstance(stride, (int, float)) or not math.isfinite(stride):
            raise PlanError('stride must be a finite number')
    if isinstance(hz, bool) or not isinstance(hz, int) or hz < 1:
        raise PlanError('hz must be a positive integer')
    duration = TROT_HALF_SECONDS / speed
    # At least four intervals preserve lift/landing even at low frame rates.
    steps = max(4, int(math.ceil(duration * hz)))
    scales = TROT_STRIDE_SCALE if stride_scale is None else stride_scale
    strides = {leg: (stride_left_mm if leg in LEFT_LEGS else stride_right_mm)
                    * scales.get(leg, 1.0)
               for leg in HIPS}
    frames = []
    for half, swing_pair in enumerate(TROT_PAIRS):
        for i in range(0 if half == 0 else 1, steps + 1):
            u = i / steps
            # Peak-and-return arc: 0 at u∈{0,1}, 1 at u=0.5. Quintic applied
            # twice gives smooth accel/decel at endpoints AND at the peak, so
            # successive cycles stitch together without a velocity jump.
            arc = quintic(2 * min(u, 1 - u))
            legs = {}
            for leg in HIPS:
                stride = strides[leg]
                x, z = REF_TOE[leg]
                if leg in swing_pair and stride != 0:
                    direction = TROT_SWING_SIGN.get(leg, +1)
                    legs[leg] = leg_command(leg, x + direction * stride * arc, z - lift_mm * arc)
                else:
                    legs[leg] = leg_command(leg, x, z)
            frames.append(Frame(t=(half + u) * duration, legs=legs))
    plan = Plan('trot_cycle[L%+.1f R%+.1f @%.1fx]' % (stride_left_mm, stride_right_mm, speed), hz, frames)
    preflight(plan)
    return plan


# ---------- Preflight ----------

def preflight(plan):
    """Walk every frame and re-verify every leg's command is within
    ANGLE_RANGE. Cheap safety net — trajectory builders already raise on IK
    failure, but a servo command that round-tripped to just outside the range
    will be caught here before anything is written to the bus."""
    for idx, frame in enumerate(plan.frames):
        for leg, cmd in frame.legs.items():
            for joint, value in (('thigh', cmd.thigh_deg), ('knee', cmd.knee_deg)):
                try:
                    _validate_servo_command(leg, joint, value)
                except PlanError as error:
                    raise PlanError('preflight: plan %s frame %d: %s'
                                    % (plan.name, idx, error)) from error
    return True
