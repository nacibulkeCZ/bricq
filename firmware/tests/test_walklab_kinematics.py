"""Tests for the walklab kinematics layer (one leg, hip frame)."""
import math

import pytest

from modes import _walklab_kinematics as kin


def test_fk_at_zero_angles_hangs_straight_down():
    x, z = kin.fk(0.0, 0.0)
    assert x == pytest.approx(0.0, abs=1e-9)
    assert z == pytest.approx(kin.L1 + kin.L2)


def test_fk_matches_hand_computed_point():
    # 30° thigh forward, knee bent 60° forward of the thigh line.
    h = math.radians(30)
    k = math.radians(60)
    x_expected = kin.L1 * math.sin(h) + kin.L2 * math.sin(h + k)
    z_expected = kin.L1 * math.cos(h) + kin.L2 * math.cos(h + k)
    x, z = kin.fk(h, k)
    assert x == pytest.approx(x_expected)
    assert z == pytest.approx(z_expected)


def test_ik_round_trip_over_reachable_sweep():
    # For every (h, k) in a conservative grid, FK→IK→FK must round-trip to the
    # original toe position on the knee-forward branch.
    for h_deg in range(-40, 41, 10):
        for k_deg in range(10, 81, 10):  # strictly positive = forward branch
            h = math.radians(h_deg)
            k = math.radians(k_deg)
            x, z = kin.fk(h, k)
            h2, k2 = kin.ik(x, z, branch=kin.BRANCH_KNEE_FORWARD)
            x2, z2 = kin.fk(h2, k2)
            assert x2 == pytest.approx(x, abs=1e-6)
            assert z2 == pytest.approx(z, abs=1e-6)


def test_ik_knee_back_branch_returns_opposite_sign_knee():
    h = math.radians(20)
    k = math.radians(45)
    x, z = kin.fk(h, k)
    _, k_forward = kin.ik(x, z, branch=kin.BRANCH_KNEE_FORWARD)
    _, k_back = kin.ik(x, z, branch=kin.BRANCH_KNEE_BACKWARD)
    assert k_forward > 0
    assert k_back < 0
    assert k_forward == pytest.approx(-k_back)


def test_ik_rejects_target_beyond_reach():
    # L1+L2 = 165.5 mm; this is well past that.
    with pytest.raises(kin.UnreachableError):
        kin.ik(500.0, 0.0)


def test_ik_rejects_target_too_close_to_hip():
    # Inside the inner annulus (|L1-L2| = 5.5 mm) is unreachable.
    with pytest.raises(kin.UnreachableError):
        kin.ik(0.5, 0.0)


def test_ik_rejects_singular_straight_leg():
    # Straight-leg pose (toe at the full L1+L2 distance below the hip).
    with pytest.raises(kin.SingularityError):
        kin.ik(0.0, kin.L1 + kin.L2)


def test_ik_rejects_singular_folded_leg():
    # Folded pose — toe meets hip within SINGULAR_EPS.
    folded_distance = abs(kin.L1 - kin.L2)
    with pytest.raises(kin.SingularityError):
        kin.ik(0.0, folded_distance)


def test_ik_branch_input_validated():
    x, z = kin.fk(math.radians(10), math.radians(30))
    with pytest.raises(ValueError, match='branch'):
        kin.ik(x, z, branch=0)


def test_reachable_strictly_inside_annulus():
    assert kin.reachable(0.0, (kin.L1 + kin.L2) * 0.8)
    assert not kin.reachable(0.0, kin.L1 + kin.L2 + 1.0)
    assert not kin.reachable(0.0, abs(kin.L1 - kin.L2) - 1.0)


def test_reachable_respects_margin():
    # Target 1 mm inside the outer limit: reachable with margin=0, unreachable
    # with margin=2 mm.
    r = kin.L1 + kin.L2 - 1.0
    assert kin.reachable(0.0, r, margin=0.0)
    assert not kin.reachable(0.0, r, margin=2.0)
