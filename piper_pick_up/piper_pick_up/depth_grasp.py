"""Grasp candidates from the depth point cloud alone (no AnyGrasp, no GPU, no licence).

Ported from the pyAgxArm pipeline (piper_auto_handover.py) and extended: fit the table as a (possibly
tilted) plane, keep the selected points that stand on it, then try many grasps - straight down,
tilted 15-45 deg from several sides, and side grasps for tall objects - with the wrist turned all the
way round, measuring the real object width for each, so the object can lie in any pose.
The object's rough shape decides which grasps come first: open containers (cup, mug, bowl) are
grasped on the rim wall away from the handle, tall objects from the side around the middle, flat
objects only steeply from above, long objects across their short side.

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
                length=length, short_axis=short_axis, points=len(obj), pts=obj, plane=(a, b, c))


TILTS = (15.0, 30.0, 45.0)       # tilted approaches (deg from straight down)
YAW_STEP = 15.0                  # wrist angles tried around each approach (deg)
SIDE_MIN_HEIGHT = 0.05           # side grasps only for objects at least this tall (m)
MAX_CANDIDATES = 60

RIM_DEPTH = 0.015                # rim grasps: tcp_link this far below the rim of an open container (m)
RIM_WIDTH = 0.030                # rim grasps: wall plus room for position error (gripper opens ~4.8 cm)
RIM_STEP = 30.0                  # rim positions tried around the container (deg)
RIM_TILTS = (0.0, 20.0)          # rim approach: straight down, and tilted with the wrist outside
TALL_RATIO = 1.3                 # taller than this times its width: "tall" (bottle, can, box on end)
FLAT_HEIGHT = 0.03               # lower than this: "flat" (only steep approaches)


SHAPES = ('auto', 'container', 'tall', 'flat', 'long', 'compact')


def _rim(o):
    """Highest layer of the object, measured from the (possibly tilted) table: centre, radius, ring stats."""
    pts = o['pts']
    a, b, c0 = o['plane']
    h = pts[:, 2] - (a * pts[:, 0] + b * pts[:, 1] + c0)
    top_h = float(np.percentile(h, 95))
    ring = pts[h > top_h - 0.015]
    if len(ring) < 10:
        return None
    lo, hi = np.percentile(ring[:, :2], 2, axis=0), np.percentile(ring[:, :2], 98, axis=0)
    c = 0.5 * (lo + hi)
    d = np.linalg.norm(ring[:, :2] - c, axis=1)
    r = float(np.percentile(d, 90))
    ang = np.degrees(np.arctan2(ring[:, 1] - c[1], ring[:, 0] - c[0]))
    sectors = np.bincount(((ang % 360.0) // RIM_STEP).astype(int), minlength=int(360 / RIM_STEP))
    return dict(ring=ring, centre=c, radius=r, d=d, ang=ang, top_h=top_h, filled=float(np.mean(d < 0.5 * max(r, 1e-3))),
                sides=int(np.sum(sectors >= 3)), n_sectors=len(sectors))


def _container(o, rim, why):
    pts, c, r, d, ang = o['pts'], rim['centre'], max(rim['radius'], 0.015), rim['d'], rim['ang']
    da = np.linalg.norm(pts[:, :2] - c, axis=1)
    ang_a = np.degrees(np.arctan2(pts[:, 1] - c[1], pts[:, 0] - c[0]))
    per, handle = {}, []
    for th in np.arange(0.0, 360.0, RIM_STEP):
        in_r = np.abs((ang - th + 180.0) % 360.0 - 180.0) < 0.5 * RIM_STEP
        in_a = np.abs((ang_a - th + 180.0) % 360.0 - 180.0) < 0.5 * RIM_STEP
        per[float(th)] = float(np.median(d[in_r])) if np.sum(in_r) >= 3 else r
        if np.sum(in_a) >= 8 and np.percentile(da[in_a], 95) > r + 0.012:
            handle.append(float(th))
    text = (f'open container (cup/mug/bowl) {why}, rim radius {r * 100:.1f} cm: grasp the rim wall '
            'with one finger inside')
    if handle:
        text += f"; handle or bump at {', '.join(f'{x:.0f}' for x in handle)} deg, avoided"
    return dict(kind='container', text=text, centre=c, radius=r, rim=per, handle=handle, top_h=rim['top_h'])


def object_shape(o, hint='auto'):
    """Rough shape of the measured object, to choose which side and type of grasp suits it.

    kind = 'container' (open top: cup, mug, bowl), 'tall', 'flat', 'long' or 'compact'. hint
    (parameter grasp_shape) forces a kind; 'auto' decides from the points. For containers the
    dict also holds the rim centre and radius, the rim radius per direction and the directions
    where something sticks out (a mug handle).
    """
    hint = str(hint or 'auto').strip().lower()
    if hint not in SHAPES:
        raise ValueError(f"grasp_shape must be one of {', '.join(SHAPES)} (got {hint!r})")
    height = o['height']
    rim = _rim(o)
    stats = (f" [top ring: middle {rim['filled'] * 100:.0f}% filled, seen on {rim['sides']}/{rim['n_sectors']} sides]"
             if rim else ' [top ring: too few points]')
    if hint == 'container':
        if rim is None:
            raise ValueError('grasp_shape:=container, but the top of the object was not seen')
        return _container(o, rim, '(set by grasp_shape)')
    if hint == 'auto' and rim and height >= 0.03 and rim['radius'] >= 0.02 \
            and rim['filled'] < 0.10 and rim['sides'] >= 0.75 * rim['n_sectors']:
        return _container(o, rim, '(detected' + stats + ')')
    texts = dict(tall='tall object: side grasps around the middle preferred (less likely to tip, '
                      'more tolerant of position error)',
                 flat='flat object: steep grasps from above only',
                 long='long object: grasp across the middle of its short side',
                 compact='compact object: grasp across its narrowest side')
    if hint == 'auto':
        if height >= TALL_RATIO * max(o['width'], 1e-3) and height >= 0.08:
            hint = 'tall'
        elif height < FLAT_HEIGHT:
            hint = 'flat'
        elif o['length'] > 2.0 * o['width']:
            hint = 'long'
        else:
            hint = 'compact'
        return dict(kind=hint, text=texts[hint] + stats)
    return dict(kind=hint, text=texts[hint] + ' (set by grasp_shape)')


def rim_grasps(o, shape):
    """Grasps on the wall of an open container: one finger inside, one outside, closing across the wall."""
    c, rim, handle = shape['centre'], shape['rim'], shape['handle']
    radial = np.asarray(o['xy'], dtype=float)
    radial = radial / np.linalg.norm(radial) if np.linalg.norm(radial) > 1e-6 else np.array([1.0, 0.0])
    down = np.array([0.0, 0.0, -1.0])
    pa, pb, pc = o['plane']
    depth_in = min(RIM_DEPTH, shape['top_h'] - FINGER_CLEARANCE)   # shallow dish: less deep
    if depth_in < 0.005:
        return []
    out = []
    for th, r in rim.items():
        gap = min(abs((th - h + 180.0) % 360.0 - 180.0) for h in handle) if handle else 180.0
        if gap < RIM_STEP:                                # on or next to the handle
            continue
        u = np.array([math.cos(math.radians(th)), math.sin(math.radians(th))])
        near_robot = float(-u @ radial)                   # 1: the rim side facing the robot
        x, y = c[0] + r * u[0], c[1] + r * u[1]
        tcp = np.array([x, y, pa * x + pb * y + pc + shape['top_h'] - depth_in])   # follows a tilted table
        u3 = np.array([u[0], u[1], 0.0])
        for tilt in RIM_TILTS:
            t = math.radians(tilt)
            a = down * math.cos(t) - u3 * math.sin(t)     # wrist outside the container, leaning in
            a = a / np.linalg.norm(a)
            closing = u3 - (u3 @ a) * a
            closing = closing / np.linalg.norm(closing)
            pen = 0.03 * (1.0 - near_robot) + 0.002 * tilt
            out.append(dict(approach=a, closing=closing, tcp=tcp.copy(), width=RIM_WIDTH, tilt=tilt,
                            label=f'rim grasp at {th:.0f} deg' + (f' tilted {tilt:.0f} deg' if tilt else ''),
                            penalty=pen, score=1.10 - pen))
    out.sort(key=lambda g: -g['score'])
    return out


def _clearance(tilt_deg):
    """How high tcp_link must stay above the table for this approach tilt (m)."""
    return FINGER_CLEARANCE if tilt_deg < 20 else 0.020 if tilt_deg < 60 else 0.015


def grasp_poses(o, max_opening, shape=None):
    """All grasps that fit the object, best first: list of dicts (approach, closing, tcp, width, ...).

    Approaches: straight down; tilted 15/30/45 deg from the robot side, the left and the right
    (15 deg also from the far side); horizontal side grasps for tall objects. For each approach the
    finger closing direction is swept all the way round in YAW_STEP steps, and the real object width
    along that direction is measured from the points, so any object pose is handled.
    """
    pts = o['pts']
    radial = np.asarray(o['xy'], dtype=float)
    radial = radial / np.linalg.norm(radial) if np.linalg.norm(radial) > 1e-6 else np.array([1.0, 0.0])
    rad3 = np.array([radial[0], radial[1], 0.0])
    left3 = np.array([-radial[1], radial[0], 0.0])
    down = np.array([0.0, 0.0, -1.0])
    up = np.array([0.0, 0.0, 1.0])
    families = [(down, rad3, 0.0, 'top-down', 0.0)]
    for tilt in TILTS:
        t = np.radians(tilt)
        for d, name, pen in ((rad3, 'robot side', 0.0), (left3, 'left', 0.05),
                             (-left3, 'right', 0.05), (-rad3, 'far side', 0.12)):
            if name == 'far side' and tilt > 15:
                continue
            families.append((down * np.cos(t) + d * np.sin(t), d, tilt, f'tilted {tilt:.0f} deg from the {name}', pen))
    kind = (shape or {}).get('kind', 'compact')
    if kind == 'flat':                                   # low objects: steep approaches only
        families = [f for f in families if f[2] <= 15.0]
    if o['height'] >= SIDE_MIN_HEIGHT:
        side_pen = (0.0, 0.04, 0.04) if kind == 'tall' else (0.20, 0.25, 0.25)
        for d, name, pen in ((rad3, 'robot side', side_pen[0]), (left3, 'left', side_pen[1]),
                             (-left3, 'right', side_pen[2])):
            families.append((d.copy(), d, 90.0, f'side grasp from the {name}', pen))
    out = []
    for a, d, tilt, label, pen in families:
        a = a / np.linalg.norm(a)
        e1 = np.cross(up, d)
        e1 /= np.linalg.norm(e1)
        e2 = np.cross(a, e1)
        pa = pts @ a
        near = float(np.percentile(pa, 2))
        depth = float(np.percentile(pa, 98)) - near
        for phi in np.arange(0.0, 360.0, YAW_STEP):
            c = np.cos(np.radians(phi)) * e1 + np.sin(np.radians(phi)) * e2
            if tilt >= 60 and abs(c[2]) > 0.5:          # side grasp: fingers must not press on the table
                continue
            b = np.cross(a, c)
            pc, pb = pts @ c, pts @ b
            c_lo, c_hi = np.percentile(pc, 2), np.percentile(pc, 98)
            width = float(c_hi - c_lo)
            if width + WIDTH_MARGIN > max_opening:
                continue
            s = near + max(min(0.5 * depth, 0.03), 0.008)    # at least 8 mm in (low objects show little side)
            tcp = a * s + c * 0.5 * (c_lo + c_hi) + b * 0.5 * (np.percentile(pb, 2) + np.percentile(pb, 98))
            floor = min(o['table'] + _clearance(tilt), o['top'] - 0.006)   # flat objects: just below the top
            if tcp[2] < floor:
                if a[2] < -0.3:                          # move back along the approach until high enough
                    tcp = tcp - a * (floor - tcp[2]) / (-a[2])
                else:
                    tcp = tcp + up * (floor - tcp[2])
            if tcp @ a < near + 0.004 or tcp[2] > o['top'] - 0.005:
                continue                                 # fingers would not reach the object
            out.append(dict(approach=a, closing=c, tcp=tcp, width=width, tilt=tilt, label=label,
                            penalty=pen))
    if out:
        w_min = min(g['width'] for g in out)
        for g in out:
            tilt_cost = -0.06 if (kind == 'tall' and g['tilt'] >= 60) else 0.004 * g['tilt']   # tall: side first
            g['score'] = 1.0 - g['penalty'] - tilt_cost - 0.4 * (g['width'] - w_min) / max_opening
        out.sort(key=lambda g: -g['score'])
    if kind == 'container' and RIM_WIDTH + WIDTH_MARGIN <= max_opening:
        out = rim_grasps(o, shape) + out                 # rim first, the others stay as fallbacks
    return out


def depth_candidates(points, mask, base_from_camera, max_opening, gripper_height=0.03, details=None,
                     shape_hint='auto'):
    """Candidates (best first) for grasping the selected object from many directions.

    points: N x 3 cloud in the camera frame; mask: selected points; base_from_camera: 4x4.
    Returns (candidates, info) - info describes the measured object for printing. If details is a
    dict it receives the base-frame points, table plane and object measurement (for obstacles).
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
    if details is not None:
        details.update(base_points=base, plane=plane, object=o, selected=m)
    shape = object_shape(o, shape_hint)
    if details is not None:
        details['shape'] = shape['kind']
    poses = grasp_poses(o, max_opening, shape)
    if not poses:
        raise ValueError(f'No grasp fits: the object is wider than {(max_opening - WIDTH_MARGIN) * 1000:.0f} mm '
                         f"in every direction (measured about {o['width'] * 1000:.0f} x {o['length'] * 1000:.0f} mm); "
                         f'the gripper opens {max_opening * 1000:.0f} mm. Pick a narrower object.')
    R_cb = T[:3, :3].T
    candidates = []
    for g in poses[:MAX_CANDIDATES]:
        R_base = np.column_stack([g['approach'], g['closing'], np.cross(g['approach'], g['closing'])])
        candidates.append(candidate_from_fields(
            g['score'], min(max_opening, g['width'] + WIDTH_MARGIN + 0.01), gripper_height, 0.0,
            R_cb @ R_base, R_cb @ (g['tcp'] - T[:3, 3])))
    if details is not None:
        details['labels'] = [g['label'] for g in poses[:MAX_CANDIDATES]]
    kinds = sorted({g['label'].split(' from')[0] for g in poses[:MAX_CANDIDATES]})
    best = poses[0]['tcp']
    info = (f"{shape['text']}; object at x {o['xy'][0]:.3f} y {o['xy'][1]:.3f} m, {o['height'] * 100:.1f} cm tall, "
            f"{o['width'] * 1000:.0f} x {o['length'] * 1000:.0f} mm, table z {o['table']:+.3f} m "
            f"(found {plane[4]}, tilt {math.degrees(math.atan(math.hypot(plane[0], plane[1]))):.1f} deg), "
            f"best grasp tcp z {best[2]:+.3f} m; {len(poses)} grasps fit ({', '.join(kinds)})")
    return candidates, info
