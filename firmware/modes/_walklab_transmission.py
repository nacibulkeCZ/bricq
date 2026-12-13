"""Ideal coaxial-belt transmission: logical servo deltas ↔ joint deltas.

The thigh servo drives the thigh directly. The knee driver sits on the body
coaxial with the thigh pivot and connects to the shank via an open timing
belt with ratio r = driver_teeth / driven_teeth. Negative r means the belt
is reversed (driver rotation produces opposite-sign knee motion).

Per BRICQ-walklab brief §2, in the rotating thigh frame an ideal open belt
with no slip satisfies  Δk = r·(Δp − Δh)  where p is the driver pulley angle.
In our control variables that is:

    Δu = Δh                            (thigh servo is direct)
    Δv = Δh + Δk / r                   (knee driver compensates thigh + adds r·Δk)
    Δh = Δu
    Δk = r · (Δv − Δu)

All quantities are DELTAS from the measured stand pose. Absolute joint angles
are unknown without calibration (not done in v1 per operator instruction);
every planner call converts a Δtoe target to Δ(h,k) and then to Δ(u,v) added
on top of the baked STAND_POSE command.
"""

# Driver teeth / driven teeth, measured on the current build.
BELT_RATIO = 35 / 45

# +1 = driver and knee rotate the same direction. -1 = belt reversed.
# Hardware bring-up: unloaded_line backward sweep lifted the foot, indicating
# the knee moved opposite the IK's desired extension. Flipped to -1.
BELT_SIGN = -1


def _signed_ratio(ratio):
    r = BELT_SIGN * BELT_RATIO if ratio is None else ratio
    if r == 0:
        raise ValueError('belt ratio must be non-zero (got 0)')
    return r


def joints_from_servos(du, dv, ratio=None):
    """Convert logical servo deltas (u, v) to joint deltas (h, k). Radians in,
    radians out — the function is unit-agnostic as long as inputs share units."""
    r = _signed_ratio(ratio)
    dh = du
    dk = r * (dv - du)
    return dh, dk


def servos_from_joints(dh, dk, ratio=None):
    """Convert joint deltas (h, k) to logical servo deltas (u, v)."""
    r = _signed_ratio(ratio)
    du = dh
    dv = dh + dk / r
    return du, dv
