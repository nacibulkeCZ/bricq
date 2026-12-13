"""Tests for the walklab motion planner."""
import math

import pytest

import hardware
from modes import _walklab_kinematics as kin
from modes import _walklab_planner as planner


# ---------- Quintic easing ----------

def test_quintic_hits_endpoints():
    assert planner.quintic(0.0) == 0.0
    assert planner.quintic(1.0) == 1.0


def test_quintic_midpoint_is_half():
    assert planner.quintic(0.5) == pytest.approx(0.5)


def test_quintic_monotonic_over_unit_interval():
    prev = -1.0
    for i in range(101):
        v = planner.quintic(i / 100)
        assert v >= prev
        prev = v


# ---------- Reference frame ----------

def test_reference_frame_commands_are_stand_pose_exactly():
    # At REF_TOE the planner joint delta is zero → servo command equals
    # the baked STAND_POSE on every leg (no rounding error at the reference).
    frame = planner.reference_frame()
    for leg, cmd in frame.legs.items():
        assert cmd.thigh_deg == hardware.STAND_POSE['thigh']
        assert cmd.knee_deg == hardware.STAND_POSE['knee']


def test_reconstruct_hip_toe_matches_ref_toe_on_reference_frame():
    frame = planner.reference_frame()
    for leg, cmd in frame.legs.items():
        x, z = planner.reconstruct_hip_toe(leg, cmd)
        ref_x, ref_z = planner.REF_TOE[leg]
        assert x == pytest.approx(ref_x, abs=0.1)
        assert z == pytest.approx(ref_z, abs=0.1)


# ---------- leg_command errors ----------

def test_leg_command_rejects_unreachable_toe():
    with pytest.raises(planner.PlanError, match='IK failed'):
        planner.leg_command('front-left', 500.0, 500.0)


def test_leg_command_rejects_toe_that_pushes_servo_out_of_range(monkeypatch):
    # Clamp ANGLE_RANGE to a narrow window so the stand-pose delta from REF_TOE
    # to any reachable offset target overshoots it. Easier than hunting the
    # specific geometry that would break the real ±90° range.
    monkeypatch.setattr(hardware, 'ANGLE_RANGE', (-5, 5))
    with pytest.raises(planner.PlanError, match='outside ANGLE_RANGE'):
        planner.leg_command('front-left', -60.0, 130.0)


# ---------- Support polygon ----------

def _rectangular_feet():
    """Four feet at their REF_TOE world positions (body at origin)."""
    return {leg: (planner.HIPS[leg][0] + planner.REF_TOE[leg][0],
                  planner.HIPS[leg][1])
            for leg in planner.HIPS}


def test_polygon_margin_positive_for_centered_four_foot_stance():
    margin = planner.polygon_margin(_rectangular_feet(), (0.0, 0.0))
    assert margin > 0


def test_polygon_margin_negative_when_com_outside_support():
    feet = _rectangular_feet()
    # Shove the CoM way beyond the front edge.
    margin = planner.polygon_margin(feet, (500.0, 0.0))
    assert margin < 0


def test_polygon_margin_requires_three_feet():
    feet = _rectangular_feet()
    only_two = dict(list(feet.items())[:2])
    with pytest.raises(planner.PlanError, match='≥3 feet'):
        planner.polygon_margin(only_two, (0.0, 0.0))


def test_three_foot_polygon_shrinks_toward_zero_margin_at_center():
    # Remove the back-left foot. The remaining triangle FL + FR + BR has an
    # edge from FL to BR running through the body — a CoM at the geometric
    # center sits very close to that edge, so the margin is small.
    feet = _rectangular_feet()
    feet.pop('back-left')
    margin = planner.polygon_margin(feet, (0.0, 0.0))
    # Smaller than the 4-foot case, could be just barely positive or negative
    # depending on symmetry. We only assert it collapsed vs. the 4-foot case.
    four_margin = planner.polygon_margin(_rectangular_feet(), (0.0, 0.0))
    assert margin < four_margin


# ---------- Body-shift solver ----------

def test_find_feasible_body_x_returns_shift_toward_opposite_diagonal(monkeypatch):
    # Slacken stability + pin CoM to origin so this test exercises geometry
    # alone (otherwise the configured BODY_COM_XY biases which way the
    # solver has to shift).
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    monkeypatch.setattr(planner, 'BODY_COM_XY', (0.0, 0.0))
    world_feet = _rectangular_feet()
    # Lifting back-left: body should shift forward-right to keep a centered
    # CoM over the FL+FR+BR triangle. In x only (v1), shift must be positive.
    body_x = planner.find_feasible_body_x('back-left', world_feet, body_dx=0.0)
    assert body_x > 0


def test_find_feasible_body_x_raises_when_margin_cannot_be_met(monkeypatch):
    # Ratchet uncertainty up so no shift in the search window can satisfy it.
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 1000.0)
    world_feet = _rectangular_feet()
    with pytest.raises(planner.PlanError, match='No feasible body_x'):
        planner.find_feasible_body_x('back-left', world_feet)


# ---------- Trajectory structure ----------

def test_body_shift_start_and_end_match_reference(monkeypatch):
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    plan = planner.body_shift(forward_mm=10.0, seconds=0.4)
    ref = planner.reference_frame()
    for name in ('first', 'last'):
        frame = plan.frames[0] if name == 'first' else plan.frames[-1]
        for leg, cmd in frame.legs.items():
            assert cmd == ref.legs[leg], '%s frame diverges on %s' % (name, leg)


def test_body_shift_planted_feet_stay_at_world_rest(monkeypatch):
    # Across every frame of body_shift the WORLD-frame foot positions must
    # stay constant — the body moves, the feet don't. We reconstruct world
    # foot x per leg per frame: within one frame, body_dx is shared across
    # legs, so (reconstructed hip_x + HIP[leg].x) differs from the world x by
    # the same body_dx. We check that the inter-leg differences match the
    # expected world layout in every frame.
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    plan = planner.body_shift(forward_mm=10.0, seconds=0.4)
    world_rest = _rectangular_feet()

    def expected_world_from_frame(frame):
        per_leg = {}
        for leg, cmd in frame.legs.items():
            hip_x, _ = planner.reconstruct_hip_toe(leg, cmd)
            per_leg[leg] = hip_x + planner.HIPS[leg][0]
        return per_leg

    for frame in plan.frames:
        got = expected_world_from_frame(frame)
        offsets = [got[leg] - world_rest[leg][0] for leg in got]
        # All four legs must report the same offset (body_dx) in this frame.
        # Tolerate ~3 mm from integer-degree servo rounding — the Jacobian
        # differs between front and back legs (they use the same IK branch but
        # mirrored REF_TOE x), so a given servo-degree rounding error maps to
        # slightly different hip-frame mm on each pair.
        assert max(offsets) - min(offsets) < 3.0


def test_unloaded_line_moves_only_the_targeted_leg(monkeypatch):
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    plan = planner.unloaded_line('front-left', length_mm=20.0, seconds=0.5)
    ref = planner.reference_frame()
    for frame in plan.frames:
        for leg in ('front-right', 'back-left', 'back-right'):
            assert frame.legs[leg] == ref.legs[leg], 'leg %s drifted' % leg


def test_unloaded_line_starts_and_ends_at_reference_toe(monkeypatch):
    # First and last frames must put the swept leg at REF_TOE — no step from
    # stand pose at t=0, no residual offset when the plan completes.
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    plan = planner.unloaded_line('front-left', length_mm=40.0, seconds=0.8)
    ref = planner.reference_frame()
    for name, frame in (('first', plan.frames[0]), ('last', plan.frames[-1])):
        assert frame.legs['front-left'] == ref.legs['front-left'], (
            '%s frame of unloaded_line is not at reference' % name)


def test_lift_and_replace_swing_foot_z_rises_then_returns(monkeypatch):
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    plan = planner.lift_and_replace('front-left')
    swing_z = [planner.reconstruct_hip_toe('front-left', f.legs['front-left'])[1]
               for f in plan.frames]
    assert min(swing_z) < planner.REF_TOE['front-left'][1] - 1  # actually lifted
    # Hip-frame z is DOWN-positive, so "lift" means smaller z.
    assert swing_z[-1] == pytest.approx(planner.REF_TOE['front-left'][1], abs=0.5)
    assert swing_z[0] == pytest.approx(planner.REF_TOE['front-left'][1], abs=0.5)


def test_one_cycle_returns_to_reference_relative_stance(monkeypatch):
    # After advancing all four feet by forward_mm and translating the body by
    # the same amount, every leg's HIP-FRAME toe position must equal REF_TOE
    # again (the body sees the same stance it started with).
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    plan = planner.one_cycle(forward_mm=15.0)
    final = plan.frames[-1]
    for leg, cmd in final.legs.items():
        x, z = planner.reconstruct_hip_toe(leg, cmd)
        ref_x, ref_z = planner.REF_TOE[leg]
        assert x == pytest.approx(ref_x, abs=1.5), 'leg %s x drift' % leg
        assert z == pytest.approx(ref_z, abs=0.5), 'leg %s z drift' % leg


def test_one_cycle_order_matches_crawl_schedule(monkeypatch):
    # The first leg to lift must be CRAWL_ORDER[0]. Detect by scanning frames
    # for the earliest one in which a leg sits noticeably above (smaller z
    # than) its REF_TOE — the first swing.
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    plan = planner.one_cycle(forward_mm=15.0)
    first_swinger = None
    for frame in plan.frames:
        for leg, cmd in frame.legs.items():
            z = planner.reconstruct_hip_toe(leg, cmd)[1]
            if z < planner.REF_TOE[leg][1] - 1.0:
                first_swinger = leg
                break
        if first_swinger:
            break
    assert first_swinger == planner.CRAWL_ORDER[0]


def test_one_cycle_never_lifts_two_feet_at_once(monkeypatch):
    # At every frame, at most one leg may have its toe meaningfully above the
    # standing height. The threshold is 5 mm (lift is 15 mm) to tolerate
    # round-trip integer-rounding noise on planted legs during large body
    # shifts, which can push reconstructed z 1–2 mm off the exact REF_TOE.
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    plan = planner.one_cycle(forward_mm=15.0)
    for frame in plan.frames:
        airborne = 0
        for leg, cmd in frame.legs.items():
            z = planner.reconstruct_hip_toe(leg, cmd)[1]
            if z < planner.REF_TOE[leg][1] - 5.0:
                airborne += 1
        assert airborne <= 1, 'frame t=%.2f has %d legs airborne' % (frame.t, airborne)


# ---------- Preflight ----------

def test_preflight_passes_on_reference_hold():
    plan = planner.reference_hold(seconds=0.2)
    assert planner.preflight(plan) is True


def test_preflight_rejects_command_outside_angle_range():
    bad = planner.LegCommand(thigh_deg=200, knee_deg=0)
    frame = planner.Frame(t=0.0, legs={'front-left': bad,
                                       'front-right': bad,
                                       'back-left': bad,
                                       'back-right': bad})
    plan = planner.Plan(name='bad', hz=planner.HZ, frames=[frame])
    with pytest.raises(planner.PlanError, match='outside'):
        planner.preflight(plan)


def test_crawl_order_is_back_left_front_left_back_right_front_right():
    # The brief §4 default: rear-left → front-left → rear-right → front-right.
    assert planner.CRAWL_ORDER == (
        'back-left', 'front-left', 'back-right', 'front-right')


# ---------- arcing_cycle ----------

def test_arcing_cycle_equal_strides_matches_one_cycle_shape(monkeypatch):
    # With equal strides, arcing_cycle should produce the same body
    # translation and end at the same relative stance as one_cycle.
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    plan = planner.arcing_cycle(stride_left_mm=15.0, stride_right_mm=15.0)
    final = plan.frames[-1]
    for leg, cmd in final.legs.items():
        x, z = planner.reconstruct_hip_toe(leg, cmd)
        ref_x, ref_z = planner.REF_TOE[leg]
        # End relative stance within round-trip noise (2mm, 0.5mm).
        assert x == pytest.approx(ref_x, abs=2.0), 'leg %s x drift' % leg
        assert z == pytest.approx(ref_z, abs=0.5), 'leg %s z drift' % leg


def test_arcing_cycle_asymmetric_strides_leaves_sides_in_different_positions(monkeypatch):
    # With left stride > right stride, after the cycle the left-side feet
    # should end FURTHER forward in hip frame than they'd be under symmetric
    # strides — because the body only translated by the average.
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    plan = planner.arcing_cycle(stride_left_mm=20.0, stride_right_mm=10.0)
    final = plan.frames[-1]
    # Left legs advanced 20, body translated (20+10)/2 = 15 → net left feet
    # +5 mm forward in hip frame vs rest.
    # Right legs advanced 10, body +15 → net right feet -5 mm back.
    left_x, _ = planner.reconstruct_hip_toe('front-left', final.legs['front-left'])
    right_x, _ = planner.reconstruct_hip_toe('front-right', final.legs['front-right'])
    ref_left_x = planner.REF_TOE['front-left'][0]
    ref_right_x = planner.REF_TOE['front-right'][0]
    assert left_x > ref_left_x  # left foot further forward than rest
    assert right_x < ref_right_x  # right foot further back than rest


def test_arcing_cycle_accepts_negative_strides_for_reverse(monkeypatch):
    # Both strides negative = reverse walk. End state should be a valid plan.
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    plan = planner.arcing_cycle(stride_left_mm=-10.0, stride_right_mm=-10.0)
    assert len(plan.frames) > 0
    # All commands within range (planner would've raised otherwise).
    planner.preflight(plan)


def test_arcing_cycle_zero_strides_holds_stand_pose(monkeypatch):
    # Both strides zero = no motion. Every frame should be the stand-pose
    # command since the swing distances are zero.
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    plan = planner.arcing_cycle(stride_left_mm=0.0, stride_right_mm=0.0)
    final = plan.frames[-1]
    ref = planner.reference_frame()
    for leg, cmd in final.legs.items():
        assert cmd == ref.legs[leg], 'leg %s differs from reference' % leg


def test_arcing_cycle_speed_parameter_affects_duration(monkeypatch):
    monkeypatch.setattr(planner, 'MIN_POLYGON_MARGIN_MM', 1.0)
    monkeypatch.setattr(planner, 'COM_UNCERTAINTY_MM', 0.0)
    slow = planner.arcing_cycle(stride_left_mm=10.0, stride_right_mm=10.0, speed=1.0)
    fast = planner.arcing_cycle(stride_left_mm=10.0, stride_right_mm=10.0, speed=2.0)
    assert fast.frames[-1].t < slow.frames[-1].t
