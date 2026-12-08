"""FK and IK for the 4-joint arm, in the base_link frame (metres, radians).

Joint 1 turns about Z. Joints 2-4 pitch about Y. Angles 0 = straight up.
"""
import math

SHOULDER_Z = 0.0355 + 0.10   # base_link origin to joint2
L2 = 0.128                 # joint2 to joint3
L3 = 0.07                  # joint3 to joint4
TOOL = 0.06 + 0.05         # joint4 to fingertip

LIMITS = [(-3.14, 3.14), (-1.57, 1.57), (-1.57, 1.57), (-1.57, 1.57)]


def forward(q):
    q1, q2, q3, q4 = q
    a, b, c = q2, q2 + q3, q2 + q3 + q4
    r = L2 * math.sin(a) + L3 * math.sin(b) + TOOL * math.sin(c)
    z = SHOULDER_Z + L2 * math.cos(a) + L3 * math.cos(b) + TOOL * math.cos(c)
    return (r * math.cos(q1), r * math.sin(q1), z)


def inverse(x, y, z):
    """Return [q1, q2, q3, q4], or None if unreachable.

    Tries to point the gripper down first, then tilts it step by step.
    """
    yaw = math.atan2(y, x)
    reach = math.hypot(x, y)
    for tilt in range(180, -1, -1):
        phi = math.radians(tilt)
        for q1, r in ((yaw, reach),
                      (yaw - math.copysign(math.pi, yaw), -reach)):
            wr = r - TOOL * math.sin(phi)
            wz = z - SHOULDER_Z - TOOL * math.cos(phi)
            d = (wr**2 + wz**2 - L2**2 - L3**2) / (2 * L2 * L3)
            if abs(d) > 1.0:
                continue
            for q3 in (math.acos(d), -math.acos(d)):
                q2 = math.atan2(wr, wz) - math.atan2(
                    L3 * math.sin(q3), L2 + L3 * math.cos(q3))
                q2 = math.atan2(math.sin(q2), math.cos(q2))
                q4 = phi - q2 - q3
                q4 = math.atan2(math.sin(q4), math.cos(q4))
                q = [q1, q2, q3, q4]
                if all(lo <= v <= hi for v, (lo, hi) in zip(q, LIMITS)):
                    return q
    return None
