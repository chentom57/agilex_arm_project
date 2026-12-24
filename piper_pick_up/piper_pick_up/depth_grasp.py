"""Top-down grasp candidates from the depth point cloud alone (no AnyGrasp, no GPU, no licence).

Ported from the pyAgxArm pipeline (piper_auto_handover.py): fit the table as a (possibly tilted)
plane, keep the selected points that stand on it, measure the object's top, centre and long axis,
and close the fingers across the short side, approaching straight down.

The result is returned as AnyGrasp-style Candidate objects in the camera (cloud) frame, so the
existing preview, ranking, planning and execution code is used unchanged. GraspNet convention:
rotation column 0 = approach, column 1 = finger closing direction; tip = translation + depth * approach.
Pure numpy (no ROS), so it can be tested offline.
"""
import math

import numpy as np

from .anygrasp_input import candidate_from_fields

TABLE_RING = (0.10, 0.60)       # table points used: this far from the base axis (m)
TABLE_BAND = (-0.15, 0.10)      # table searched within this height range in base_link (m)
TABLE_MAX_SLOPE = 0.10          # steeper fitted planes are rejected (about 6 deg)
OBJ_MIN_HEIGHT = 0.012          # selected points lower than this above the table are table (m)
OBJ_MAX_HEIGHT = 0.20           # ... higher than this are not the object (m)
OBJ_MIN_POINTS = 40
FINGER_CLEARANCE = 0.025        # tcp_link stays this high above the table (fingertips below it) (m)
WIDTH_MARGIN = 0.008            # gripper opening must exceed the object width by this (m)


LOCAL_RING = (0.04, 0.20)       # local table points: this far (horizontally) from the selected object (m)
LOCAL_BAND = 0.60               # ... and within this height of the object (m)


def _plane_from(q, z_lo, z_hi, min_points, min_inliers):
    """Histogram mode, then iterated least squares; (a, b, c, inliers) or None."""
    if len(q) < min_points:
        return None
    hist, edges = np.histogram(q[:, 2], bins=np.arange(z_lo, z_hi + 1e-9, 0.004))
    k = int(np.argmax(hist))
    a = b = 0.0
    c = 0.5 * (edges[k] + edges[k + 1])
    inl = q
    for tol in (0.03, 0.015, 0.008, 0.005):
        res = q[:, 2] - (a * q[:, 0] + b * q[:, 1] + c)
        inl = q[np.abs(res) < tol]
        if len(inl) < min_inliers:
            return None
        A = np.c_[inl[:, 0], inl[:, 1], np.ones(len(inl))]
        a, b, c = np.linalg.lstsq(A, inl[:, 2], rcond=None)[0]
    if math.hypot(a, b) > TABLE_MAX_SLOPE:
        a = b = 0.0
        c = float(np.median(inl[:, 2]))
    return float(a), float(b), float(c), len(inl)


def fit_table_local(base_pts, mask):
    """Table right around the selected object (works on cluttered desks, any table height)."""
    sel = base_pts[mask]
    if len(sel) == 0:
        return None
    centre = np.median(sel[:, :2], axis=0)
    top = float(np.percentile(sel[:, 2], 90))
    d = np.linalg.norm(base_pts[:, :2] - centre, axis=1)
    q = base_pts[~mask & (d > LOCAL_RING[0]) & (d < LOCAL_RING[1])
                 & (base_pts[:, 2] < top) & (base_pts[:, 2] > top - LOCAL_BAND)]
    return _plane_from(q, top - LOCAL_BAND, top, 150, 100)


def fit_table(base_pts, mask=None):
    """Robust plane z = a*x + b*y + c; returns (a, b, c, inliers, how) or None.

    First around the selected object (if a mask is given), then in a ring around the robot base.
    """
    if mask is not None:
        plane = fit_table_local(base_pts, np.asarray(mask, dtype=bool))
        if plane is not None:
            return (*plane, 'around the object')
    r = np.hypot(base_pts[:, 0], base_pts[:, 1])
    q = base_pts[(r > TABLE_RING[0]) & (r < TABLE_RING[1])
                 & (base_pts[:, 2] > TABLE_BAND[0]) & (base_pts[:, 2] < TABLE_BAND[1])]
    plane = _plane_from(q, TABLE_BAND[0], TABLE_BAND[1], 300, 200)
    return None if plane is None else (*plane, 'around the robot base')


def measure_object(base_pts, mask, plane):
    """Object standing on the table inside the selection: dict or raises ValueError."""
    a, b, c = plane[:3]
    sel = base_pts[mask]
    h = sel[:, 2] - (a * sel[:, 0] + b * sel[:, 1] + c)
    obj = sel[(h > OBJ_MIN_HEIGHT) & (h < OBJ_MAX_HEIGHT)]
    if len(obj) < OBJ_MIN_POINTS:
        raise ValueError(f'Only {len(obj)} selected points stand above the table '
                         f'(need {OBJ_MIN_POINTS}); select the object tighter, or is it flatter than '
                         f'{OBJ_MIN_HEIGHT * 100:.1f} cm?')
    centre = np.median(obj[:, :2], axis=0)                       # drop stray points far away
    obj = obj[np.linalg.norm(obj[:, :2] - centre, axis=1) < 0.10]
    if len(obj) < OBJ_MIN_POINTS:
        raise ValueError('The selected points above the table are too scattered for one object')
    xy = obj[:, :2] - obj[:, :2].mean(axis=0)
    w, v = np.linalg.eigh(np.cov(xy.T))
    long_axis = v[:, int(np.argmax(w))]
    short_axis = np.array([-long_axis[1], long_axis[0]])
    along_s = xy @ short_axis
    along_l = xy @ long_axis
    width = float(np.percentile(along_s, 98) - np.percentile(along_s, 2))
    length = float(np.percentile(along_l, 98) - np.percentile(along_l, 2))
    mid = obj[:, :2].mean(axis=0) + short_axis * 0.5 * (np.percentile(along_s, 98) + np.percentile(along_s, 2)) \
        + long_axis * 0.5 * (np.percentile(along_l, 98) + np.percentile(along_l, 2))
    table_z = a * mid[0] + b * mid[1] + c
    top = float(np.percentile(obj[:, 2], 95))
    return dict(xy=mid, top=top, table=float(table_z), height=top - table_z, width=width,
                length=length, short_axis=short_axis, points=len(obj))


def depth_candidates(points, mask, base_from_camera, max_opening, gripper_height=0.03):
    """Candidates (best first) for a top-down grasp of the selected object.

    points: N x 3 cloud in the camera frame; mask: selected points; base_from_camera: 4x4.
    Returns (candidates, info) - info describes the measured object for printing.
    """
    T = np.asarray(base_from_camera, dtype=float)
    pts = np.asarray(points, dtype=float)
    base = pts @ T[:3, :3].T + T[:3, 3]
    m = np.asarray(mask, dtype=bool)
    plane = fit_table(base, m)
    if plane is None:
        sel = base[m]
        where = (f'selection centre x {np.median(sel[:, 0]):.3f} y {np.median(sel[:, 1]):.3f} '
                 f'z {np.median(sel[:, 2]):+.3f} m' if len(sel) else 'empty selection')
        raise ValueError('Could not find the table: need a flat, visible table surface 4-20 cm around '
                         f'the selected object ({where}). Draw the box around the object only, and '
                         'make sure the table next to it is visible to the camera.')
    o = measure_object(base, m, plane)
    need = o['width'] + WIDTH_MARGIN
    if need > max_opening:
        raise ValueError(f"Object is {o['width'] * 1000:.0f} mm wide; the gripper opens "
                         f'{max_opening * 1000:.0f} mm. Pick a narrower object or side.')
    depth_into = min(0.5 * o['height'], 0.03)
    z = max(o['top'] - depth_into, o['table'] + FINGER_CLEARANCE)
    if z > o['top'] - 0.005:
        z = o['top'] - 0.005
    tcp = np.array([o['xy'][0], o['xy'][1], z])
    width = min(max_opening, need + 0.01)
    R_cb = T[:3, :3].T
    candidates = []
    approach = np.array([0.0, 0.0, -1.0])
    for k, flip in enumerate((1.0, -1.0)):                  # same grasp, wrist turned 180 deg
        for tilt_deg, score in ((0.0, 0.9), (8.0, 0.7)):    # small tilt helps reach the far side
            s = np.array([*(flip * o['short_axis']), 0.0])
            radial = np.array([tcp[0], tcp[1], 0.0])
            radial = radial / max(np.linalg.norm(radial), 1e-9)
            t = math.radians(tilt_deg)
            appr = approach * math.cos(t) + radial * math.sin(t)
            appr /= np.linalg.norm(appr)
            closing = s - appr * (s @ appr)
            closing /= np.linalg.norm(closing)
            third = np.cross(appr, closing)
            R_base = np.column_stack([appr, closing, third])
            candidates.append(candidate_from_fields(
                score - 0.05 * k, width, gripper_height, 0.0,
                R_cb @ R_base, R_cb @ (tcp - T[:3, 3])))
    info = (f"object at x {tcp[0]:.3f} y {tcp[1]:.3f} m, {o['height'] * 100:.1f} cm tall, "
            f"{o['width'] * 1000:.0f} x {o['length'] * 1000:.0f} mm, table z {o['table']:+.3f} m "
            f"(found {plane[4]}, tilt {math.degrees(math.atan(math.hypot(plane[0], plane[1]))):.1f} deg), "
            f"grasp tcp z {z:+.3f} m")
    return candidates, info
