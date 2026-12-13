"""Forward and inverse kinematics for a single leg in its hip frame.

Conventions (per BRICQ-walklab brief §2):
    x forward, z down (ground is +z from the hip)
    h = absolute thigh angle from downward vertical toward forward (radians)
    k = signed knee angle relative to the thigh (radians)
    b = h + k = absolute shank angle

Positive branch (knee forward) and negative branch (knee backward) are the
two IK assembly solutions for a reachable toe target.
"""
import math

# Measured on the current build (mm). Hip pivot → knee pivot, knee pivot → toe.
L1 = 85.5
L2 = 80.0

# |D| must stay strictly < 1 for acos. Reject beyond REACH_EPS as unreachable,
# and inside SINGULAR_EPS of the folded/straight extremes as singular — the
# Jacobian collapses there and IK derivatives blow up.
REACH_EPS = 1e-6
SINGULAR_EPS = 1e-3

BRANCH_KNEE_FORWARD = +1
BRANCH_KNEE_BACKWARD = -1


class KinematicsError(ValueError):
    """Raised when a toe target cannot be commanded safely."""


class UnreachableError(KinematicsError):
    """Target toe position is outside the annulus |L1 − L2| ≤ r ≤ L1 + L2."""


class SingularityError(KinematicsError):
    """Target toe position lies within SINGULAR_EPS of a folded/straight pose."""


def fk(h, k):
    """Toe (x, z) in the hip frame from joint angles (radians)."""
    x = L1 * math.sin(h) + L2 * math.sin(h + k)
    z = L1 * math.cos(h) + L2 * math.cos(h + k)
    return x, z


def ik(x, z, branch=BRANCH_KNEE_FORWARD):
    """Joint angles (h, k) in radians for a toe target (x, z) in the hip frame.

    `branch` picks the IK assembly (+1 = knee forward, -1 = knee back). Raises
    UnreachableError if the target is outside the leg's annulus, and
    SingularityError if the target sits close enough to the folded/straight
    limits that IK is ill-conditioned.
    """
    if branch not in (BRANCH_KNEE_FORWARD, BRANCH_KNEE_BACKWARD):
        raise ValueError('branch must be ±1, got %r' % (branch,))
    numerator = x * x + z * z - L1 * L1 - L2 * L2
    D = numerator / (2 * L1 * L2)
    if D < -1 - REACH_EPS or D > 1 + REACH_EPS:
        raise UnreachableError(
            'Target (x=%.3f, z=%.3f) outside reach (D=%.4f).' % (x, z, D))
    if abs(D) > 1 - SINGULAR_EPS:
        raise SingularityError(
            'Target (x=%.3f, z=%.3f) at singular pose (D=%.4f).' % (x, z, D))
    # Floating-point creep can nudge D a hair past ±1 even after the reach
    # check; clamp before acos.
    D = max(-1.0, min(1.0, D))
    k = branch * math.acos(D)
    h = math.atan2(x, z) - math.atan2(L2 * math.sin(k), L1 + L2 * math.cos(k))
    return h, k


def reachable(x, z, margin=0.0):
    """True if (x, z) is strictly inside the reachable annulus by `margin` mm."""
    r = math.hypot(x, z)
    return abs(L1 - L2) + margin < r < L1 + L2 - margin
