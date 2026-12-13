"""Tests for the ideal coaxial-belt transmission model.

The three worked examples from BRICQ-walklab brief §6 appear verbatim below:
  * r=1, +10° hip with fixed driver → -10° relative knee change
  * r=1, holding knee angle requires +10° driver when thigh moves +10°
  * r=0.5, +10° hip and +5° relative knee require +20° driver
"""
import math

import pytest

from modes import _walklab_transmission as tx


def test_ideal_belt_fixed_driver_knee_moves_opposite_thigh():
    # r = 1: Δu = +10°, Δv = 0 → Δk = r · (Δv − Δu) = -10°.
    dh, dk = tx.joints_from_servos(math.radians(10), 0.0, ratio=1.0)
    assert dh == pytest.approx(math.radians(10))
    assert dk == pytest.approx(math.radians(-10))


def test_ideal_belt_holding_knee_requires_driver_to_track_thigh():
    # r = 1: Δh = +10°, Δk = 0 → Δu = +10°, Δv = +10°.
    du, dv = tx.servos_from_joints(math.radians(10), 0.0, ratio=1.0)
    assert du == pytest.approx(math.radians(10))
    assert dv == pytest.approx(math.radians(10))


def test_half_ratio_mixed_motion_requires_amplified_driver():
    # r = 0.5: Δh = +10°, Δk = +5° → Δu = +10°, Δv = Δh + Δk/r = 10 + 10 = 20°.
    du, dv = tx.servos_from_joints(math.radians(10), math.radians(5), ratio=0.5)
    assert du == pytest.approx(math.radians(10))
    assert dv == pytest.approx(math.radians(20))


def test_servos_and_joints_round_trip():
    # For a sweep of (u, v) deltas and belt ratios, going servos→joints→servos
    # must recover the input exactly.
    for ratio in (1.0, 0.5, 2.0, -1.0, 1.5):
        for du_deg in range(-30, 31, 10):
            for dv_deg in range(-30, 31, 10):
                du = math.radians(du_deg)
                dv = math.radians(dv_deg)
                dh, dk = tx.joints_from_servos(du, dv, ratio=ratio)
                du2, dv2 = tx.servos_from_joints(dh, dk, ratio=ratio)
                assert du2 == pytest.approx(du)
                assert dv2 == pytest.approx(dv)


def test_negative_ratio_reverses_knee_direction():
    # Reversed belt: same driver motion drives the knee the opposite way.
    _, dk_pos = tx.joints_from_servos(0.0, math.radians(10), ratio=+1.0)
    _, dk_neg = tx.joints_from_servos(0.0, math.radians(10), ratio=-1.0)
    assert dk_pos == pytest.approx(-dk_neg)


def test_zero_ratio_rejected():
    with pytest.raises(ValueError, match='non-zero'):
        tx.joints_from_servos(0.1, 0.1, ratio=0.0)
    with pytest.raises(ValueError, match='non-zero'):
        tx.servos_from_joints(0.1, 0.1, ratio=0.0)


def test_default_ratio_is_signed_module_constant():
    # When ratio is omitted, BELT_SIGN * BELT_RATIO must be used. Guards against
    # accidental drift between the default and the constants.
    du, dv = math.radians(5), math.radians(7)
    expected = tx.joints_from_servos(du, dv, ratio=tx.BELT_SIGN * tx.BELT_RATIO)
    assert tx.joints_from_servos(du, dv) == expected
