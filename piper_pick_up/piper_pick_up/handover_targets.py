"""Handover target candidates near the palm, most preferred first.

Pure numpy/scipy (no ROS), so it can be tested offline. Ported from the pyAgxArm handover
pipeline (piper_auto_handover.py): instead of one goal straight above the palm with the
current TCP orientation (often unreachable for a 6-axis arm), offer several positions in
front of / above the hand and several gripper orientations; the planner takes the first
one that has an IK solution and a collision-free path.

tcp_link convention (agx_arm model): +Z = approach direction, Y = finger opening direction.
"""
import math

import numpy as np
from scipy.spatial.transform import Rotation


def approach_rotation(direction, yaw_hint=0.0):
    """Rotation whose +Z points along `direction`; the fingers (Y) open horizontally."""
    z = np.asarray(direction, dtype=float)
    z = z / np.linalg.norm(z)
    y = np.cross([0.0, 0.0, 1.0], z)
    if np.linalg.norm(y) < 1e-6:                      # pointing straight up or down
        y = np.array([-math.sin(yaw_hint), math.cos(yaw_hint), 0.0])
    y = y / np.linalg.norm(y)
    x = np.cross(y, z)
    return Rotation.from_matrix(np.column_stack([x, y, z]))


def _clamp(v, lo, hi):
    return min(max(v, lo), hi)


def handover_candidates(palm, tcp_xyz, tcp_rot, s):
    """Return [(label, xyz, Rotation)] in order of preference.

    palm, tcp_xyz: base-frame positions (m); tcp_rot: current tcp_link orientation (Rotation);
    s: settings with handover_{standoff,vertical_offset,min_radius,max_radius,min_z,max_z}.
    """
    palm = np.asarray(palm, dtype=float)
    rmin, rmax = float(s['handover_min_radius']), float(s['handover_max_radius'])
    zmin, zmax = float(s['handover_min_z']), float(s['handover_max_z'])
    r = math.hypot(palm[0], palm[1])
    az = math.atan2(palm[1], palm[0])
    u = np.array([math.cos(az), math.sin(az), 0.0])           # base -> hand, horizontal
    az_now = math.atan2(tcp_xyz[1], tcp_xyz[0])
    facing = Rotation.from_euler('z', az - az_now) * tcp_rot  # current tilt, turned to the hand
    out = []
    standoff = float(s['handover_standoff'])
    for extra in (0.0, 0.04):
        rt = _clamp(r - standoff - extra, rmin, rmax)
        if rt > r - 0.03:                                       # would be at or past the palm
            continue
        pos = u * rt + np.array([0.0, 0.0, _clamp(palm[2] + 0.02, zmin, zmax)])
        tag = f'{(standoff + extra) * 100:.0f} cm in front of the hand'
        for tilt in (0, 30, 55):
            t = math.radians(tilt)
            out.append((f'{tag}, gripper {tilt} deg down', pos,
                        approach_rotation(u * math.cos(t) + np.array([0.0, 0.0, -math.sin(t)]))))
        out.append((f'{tag}, current tilt turned to the hand', pos, facing))
    above = palm + np.array([0.0, 0.0, float(s['handover_vertical_offset'])])
    ra = math.hypot(above[0], above[1])
    if ra > rmax:
        above[:2] *= rmax / ra
    above[2] = _clamp(above[2], zmin, zmax)
    out.append(('above the hand, gripper down', above, approach_rotation([0.0, 0.0, -1.0], az)))
    out.append(('above the hand, current tilt turned to the hand', above, facing))
    out.append(('above the hand, current orientation', above, tcp_rot))
    return out
