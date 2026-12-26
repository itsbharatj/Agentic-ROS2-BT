"""Closed-form kinematics for the YAM arm with the tool pointing straight down.

Joints 2, 3 and 4 are parallel, so a straight-down tool is a planar two-link problem
(shoulder -> elbow -> wrist) with joint 5 at zero, joint 1 setting the bearing and joint 6 the yaw.
Lengths come from the v1 URDF in yam_description; test_kinematics.py checks them against its FK.
"""
import math

SHOULDER_R, SHOULDER_Z = 0.0200, 0.1135      # joint 2 axis, from the base axis / table
ELBOW = (-0.263999, 0.0)                     # joint2 -> joint3 at q=0 (r, z)
WRIST = (0.244999, 0.0600005)                # joint3 -> joint4 at q=0 (r, z)
TOOL = 0.2443                                # joint4 -> tcp along the approach axis
L1 = math.hypot(*ELBOW)
L2 = math.hypot(*WRIST)
A1 = math.atan2(ELBOW[1], ELBOW[0])
A2 = math.atan2(WRIST[1], WRIST[0])
LIMITS = [(-2.61799, 3.14159), (0.0, 3.66519), (0.0, 3.14159), (-1.69297, 1.5708), (-1.5708, 1.5708), (-2.0944, 2.0944)]
MAX_REACH = L1 + L2


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def ik_down(x, y, z, yaw, near_q6=0.0):
    """Joints that put the fingertip point at (x, y, z), tool down, or None if out of reach.

    yaw is honoured modulo 180 degrees (the gripper looks the same turned half round); the
    solution whose joint 6 is closest to near_q6 is returned.
    """
    q1 = math.atan2(y, x)
    r, h = math.hypot(x, y) - SHOULDER_R, z + TOOL - SHOULDER_Z
    d = math.hypot(r, h)
    if d > MAX_REACH - 1e-4 or d < abs(L1 - L2) + 1e-4:
        return None
    best = None
    c = (d * d - L1 * L1 - L2 * L2) / (2 * L1 * L2)
    bend = math.acos(max(-1.0, min(1.0, c)))
    for s in (1.0, -1.0):
        # absolute angles (counter-clockwise in the r-z plane) of upper arm and forearm
        up = math.atan2(h, r) + s * math.atan2(L2 * math.sin(bend), L1 + L2 * math.cos(bend))
        fore = up - s * bend
        # rotating by q2 about +y is clockwise in r-z; q3 and q4 turn the other way
        q2 = (A1 - up) % (2 * math.pi)
        q3 = (fore - A2 + q2) % (2 * math.pi)
        q4 = wrap(q2 - q3 - math.pi / 2)
        for k in (-1, 0, 1, 2, -2):
            q6 = wrap(q1 - yaw) + k * math.pi
            q = [q1, q2, q3, q4, 0.0, q6]
            if all(lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS)):
                cost = abs(q6 - near_q6)
                if best is None or cost < best[0]:
                    best = (cost, q)
    return best[1] if best else None


def fk_down(q):
    """(x, y, z, yaw, tilt) of the fingertip point; tilt is the angle from straight down. Needs q5 = 0."""
    up, fore = A1 - q[1], A2 - q[1] + q[2]
    pitch = q[1] - q[2] - q[3]
    r = SHOULDER_R + L1 * math.cos(up) + L2 * math.cos(fore) + TOOL * math.cos(pitch)
    z = SHOULDER_Z + L1 * math.sin(up) + L2 * math.sin(fore) - TOOL * math.sin(pitch)
    return r * math.cos(q[0]), r * math.sin(q[0]), z, wrap(q[0] - q[5]), abs(wrap(pitch - math.pi / 2)) + abs(q[4])
