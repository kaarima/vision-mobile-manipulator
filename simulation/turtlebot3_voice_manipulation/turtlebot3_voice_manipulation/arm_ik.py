"""Closed-form inverse kinematics for the OpenMANIPULATOR-X on a Waffle Pi.

joint1 turns the whole arm. joints 2, 3 and 4 move in one vertical plane, so the
problem is a two-link arm plus a wrist angle. Lengths come from the robot's URDF.
"""
import math

JOINT1_X = -0.092 + 0.012                      # joint1, from base_footprint
JOINT2_Z = 0.010 + 0.091 + 0.017 + 0.0595
UPPER = math.hypot(0.024, 0.128)               # joint2 -> joint3
UPPER_OFFSET = math.atan2(0.024, 0.128)        # this link is not straight
FOREARM = 0.124                                # joint3 -> joint4
HAND = 0.126                                   # joint4 -> between the fingers

LIMITS = [(-0.9 * math.pi, 0.9 * math.pi), (-0.57 * math.pi, 0.5 * math.pi),
          (-0.3 * math.pi, 0.44 * math.pi), (-0.57 * math.pi, 0.65 * math.pi)]


def forward(q):
    """Joint angles -> (x, y, z, pitch) of the hand in base_footprint."""
    upper, forearm, pitch = q[1] + UPPER_OFFSET, q[1] + q[2], q[1] + q[2] + q[3]
    reach = UPPER * math.sin(upper) + FOREARM * math.cos(forearm) + HAND * math.cos(pitch)
    z = JOINT2_Z + UPPER * math.cos(upper) - FOREARM * math.sin(forearm) - HAND * math.sin(pitch)
    return JOINT1_X + reach * math.cos(q[0]), reach * math.sin(q[0]), z, pitch


def inverse(x, y, z, pitch):
    """Hand position and downward pitch -> [q1, q2, q3, q4], or None if out of reach."""
    q1 = math.atan2(y, x - JOINT1_X)
    r = math.hypot(x - JOINT1_X, y) - HAND * math.cos(pitch)      # wrist, in the arm's plane
    h = z - JOINT2_Z + HAND * math.sin(pitch)
    d = math.hypot(r, h)
    if d > UPPER + FOREARM or d < abs(UPPER - FOREARM) or d == 0:
        return None
    cos_shoulder = (UPPER**2 + d**2 - FOREARM**2) / (2 * UPPER * d)
    rise = math.atan2(h, r) + math.acos(max(-1.0, min(1.0, cos_shoulder)))   # elbow up
    q2 = math.pi / 2 - rise - UPPER_OFFSET
    forearm = -math.atan2(h - UPPER * math.sin(rise), r - UPPER * math.cos(rise))
    q = [q1, q2, forearm - q2, pitch - forearm]
    return q if all(lo <= a <= hi for a, (lo, hi) in zip(q, LIMITS)) else None


def plan_pick(x, y, z, above=0.06, lift=0.12, pitches=(70, 60, 50, 40, 30)):
    """Joint angles for [above the cube, at the cube, lifted], or None if out of reach.

    The hand keeps the same angle for the three points. Steep angles are tried first:
    they push the cube less.
    """
    for degrees in pitches:
        points = [inverse(x, y, height, math.radians(degrees)) for height in (z + above, z, z + lift)]
        if all(points):
            return points
    return None
