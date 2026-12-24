"""Obstacle boxes for MoveIt from one camera snapshot (pure numpy, testable offline).

Everything the camera sees around the robot becomes a collision obstacle, EXCEPT:
  * the table itself (points close to the fitted table plane) - the table is a separate box,
  * the object we want to pick (a cylinder around it, so the fingers may touch it),
  * the robot's own body (points close to its links at the start pose),
  * points far outside the robot's reach.

The rest is put on a voxel grid; each vertical run of filled voxels becomes one box, so a
cup or a box next to the target becomes one or a few tall boxes. The boxes are padded so
the planned path keeps a safety gap. Space hidden behind objects is unknown to the camera
and is treated as free: keep the robot side of the scene visible to the camera.
"""
import numpy as np

TABLE_GAP = 0.015          # points less than this above the table are table (m)
OBJECT_MARGIN = 0.02       # extra free radius around the target object (m)
OBJECT_HEADROOM = 0.10     # free space kept above the target object's top (m)
ROBOT_RADIUS = 0.09        # points this close to the robot's links are the robot (m)
POST_RADIUS = 0.12         # points this close to the base axis and below 0.20 m are the post (m)
REACH = 0.75               # ignore points further than this from the base axis (m)
MAX_HEIGHT = 0.70          # ignore points higher than this (m)


def _seg_distance(p, a, b):
    """Distance from points p (N x 3) to segment a-b."""
    ab = b - a
    t = np.clip(((p - a) @ ab) / max(float(ab @ ab), 1e-12), 0.0, 1.0)
    return np.linalg.norm(p - (a + t[:, None] * ab), axis=1)


def remove_robot(points, chain, extra=(), radius=ROBOT_RADIUS):
    """Drop points near the robot: segments along the link chain plus spheres at extra links."""
    keep = np.ones(len(points), dtype=bool)
    chain = [np.asarray(c, dtype=float) for c in chain]
    for a, b in zip(chain[:-1], chain[1:]):
        keep &= _seg_distance(points, a, b) > radius
    for c in extra:
        keep &= np.linalg.norm(points - np.asarray(c, dtype=float), axis=1) > radius
    r = np.hypot(points[:, 0], points[:, 1])
    keep &= ~((r < POST_RADIUS) & (points[:, 2] < 0.20))
    return points[keep]


def obstacle_points(base_pts, plane, obj, chain=(), extra=()):
    """Scene points (base frame) that are obstacles for the pick."""
    a, b, c = plane[:3]
    p = np.asarray(base_pts, dtype=float)
    p = p[np.isfinite(p).all(axis=1)]
    r = np.hypot(p[:, 0], p[:, 1])
    p = p[(r < REACH) & (p[:, 2] < MAX_HEIGHT)]
    h = p[:, 2] - (a * p[:, 0] + b * p[:, 1] + c)
    p = p[h > TABLE_GAP]
    clear = 0.5 * float(np.hypot(obj['width'], obj['length'])) + OBJECT_MARGIN
    d = np.linalg.norm(p[:, :2] - np.asarray(obj['xy'])[None, :], axis=1)
    p = p[~((d < clear) & (p[:, 2] < obj['top'] + OBJECT_HEADROOM))]
    if len(chain) or len(extra):
        p = remove_robot(p, chain, extra)
    return p


def voxel_boxes(points, voxel=0.02, pad=0.01, min_count=3, max_boxes=2500):
    """Merge filled voxels into vertical boxes: returns (N x 6 [cx cy cz sx sy sz], voxel used)."""
    p = np.asarray(points, dtype=float)
    while True:
        if len(p) == 0:
            return np.zeros((0, 6)), voxel
        keys = np.floor(p / voxel).astype(np.int64)
        cells, counts = np.unique(keys, axis=0, return_counts=True)
        cells = cells[counts >= min_count]
        if len(cells) == 0:
            return np.zeros((0, 6)), voxel
        order = np.lexsort((cells[:, 2], cells[:, 1], cells[:, 0]))
        cells = cells[order]
        new_run = np.ones(len(cells), dtype=bool)
        new_run[1:] = ((cells[1:, 0] != cells[:-1, 0]) | (cells[1:, 1] != cells[:-1, 1])
                       | (cells[1:, 2] != cells[:-1, 2] + 1))
        starts = np.flatnonzero(new_run)
        ends = np.r_[starts[1:], len(cells)] - 1
        if len(starts) <= max_boxes:
            break
        voxel *= 1.5                      # too many boxes: coarser grid
    lo = cells[starts].astype(float) * voxel
    hi = (cells[ends].astype(float) + 1.0) * voxel
    centre = 0.5 * (lo + hi)
    size = (hi - lo) + 2.0 * pad
    return np.c_[centre, size], voxel


def table_patch(obj, plane, half=0.15, thickness=0.04, gap=0.004):
    """A table box under the object at the fitted height (protects the fingers on raised surfaces)."""
    a, b, c = plane[:3]
    x, y = (float(v) for v in obj['xy'])
    top = a * x + b * y + c - gap
    return np.array([x, y, top - 0.5 * thickness, 2 * half, 2 * half, thickness])
