"""Pure geometry and PointCloud2 decoding for a fixed eye-on-base camera."""
import re

import numpy as np
from .anygrasp_input import rigid_transform
def validate_settings(s):
    for key in ('cloud_timeout', 'cloud_max_age', 'voxel_size', 'max_camera_depth',
                'inference_timeout', 'gripper_height', 'pregrasp_distance'):
        if not np.isfinite(s[key]) or s[key] <= 0:
            raise ValueError(f'{key} must be positive and finite')
    if s['pregrasp_distance'] > 0.3:
        raise ValueError('pregrasp_distance must be <= 0.3 m')
    for key in ('max_points', 'min_roi_points'):
        if type(s[key]) is not int or s[key] < 1:
            raise ValueError(f'{key} must be a positive integer')
    if s['max_points'] < s['min_roi_points']:
        raise ValueError('max_points must be >= min_roi_points')
    for key in ('max_velocity_scaling_factor', 'max_acceleration_scaling_factor'):
        if not np.isfinite(s[key]) or not 0 < s[key] <= 1:
            raise ValueError(f'{key} must be in (0, 1]')
    if not np.isfinite(s['tcp_offset']) or not 0 <= s['tcp_offset'] <= .5:
        raise ValueError('tcp_offset must be in [0, 0.5] m')
    if s['anygrasp_backend'] not in {'docker', 'conda', 'depth'}:
        raise ValueError("anygrasp_backend must be 'docker', 'conda' or 'depth'")
    if s['release_mode'] not in {'auto', 'button'}:
        raise ValueError("release_mode must be 'auto' or 'button'")
    for key in ('handover_standoff', 'handover_ik_timeout', 'touch_distance', 'touch_hold_seconds'):
        if not np.isfinite(s[key]) or s[key] <= 0:
            raise ValueError(f'{key} must be positive and finite')
    if type(s['touch_points']) is not int or s['touch_points'] < 1 or type(s['handover_max_plans']) is not int \
            or s['handover_max_plans'] < 1:
        raise ValueError('touch_points and handover_max_plans must be positive integers')
    if s['gripper_backend'] not in {'ros', 'none'}:
        raise ValueError('Invalid gripper backend or port')
    if s['tool_link'] != 'tcp_link' or s['tcp_offset'] != 0.0:
        raise ValueError('Piper plans at tcp_link; tcp_offset must be 0')
    if not re.fullmatch(r'[a-zA-Z0-9][a-zA-Z0-9_.-]*', s['docker_container']):
        raise ValueError('Invalid Docker container name')
    for key in ('base_frame', 'pointcloud_topic', 'color_image_topic', 'color_camera_info_topic',
                'exchange_dir', 'grasp_tool_config'):
        if not s[key]:
            raise ValueError(f'{key} cannot be empty')
    for key in ('docker_sdk_dir', 'checkpoint_path'):
        if not s[key].startswith('/'):
            raise ValueError(f'{key} must be an absolute container path')


def transform_points(points, transform):
    """Transform an N x 3 point cloud into the target coordinate frame."""
    points = np.asarray(points, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('Point cloud must have shape N x 3')
    matrix = rigid_transform(transform, 'point cloud transform')
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def decode_xyz(msg):
    """Decode XYZ respecting endianness, field offsets and organized row padding."""
    if msg.width < 1 or msg.height < 1 or msg.point_step < 1:
        raise ValueError('Empty PointCloud2')
    packed_row_step = msg.width * msg.point_step
    row_step = msg.row_step
    # Some publishers flatten a valid one-row cloud but leave row_step from the
    # original organized cloud. With one row, the packed payload itself defines
    # the only stride; there is no inter-row padding to skip.
    if msg.height == 1 and len(msg.data) >= packed_row_step and row_step > len(msg.data):
        row_step = packed_row_step
    if row_step < packed_row_step or len(msg.data) < row_step * msg.height:
        raise ValueError(
            'Truncated PointCloud2 data or invalid row_step: '
            f'width={msg.width}, height={msg.height}, point_step={msg.point_step}, '
            f'row_step={msg.row_step}, data_len={len(msg.data)}')
    fields = {f.name: f for f in msg.fields}
    columns = []
    for name in 'xyz':
        f = fields.get(name)
        if f is None or f.count != 1 or f.datatype not in (7, 8):
            raise ValueError('PointCloud2 requires scalar FLOAT32/FLOAT64 x/y/z fields')
        dtype = np.dtype(('>' if msg.is_bigendian else '<') + ('f4' if f.datatype == 7 else 'f8'))
        if f.offset < 0 or f.offset + dtype.itemsize > msg.point_step:
            raise ValueError('PointCloud2 field outside point_step')
        column = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                            offset=f.offset, strides=(row_step, msg.point_step))
        columns.append(column.reshape(-1))
    return np.column_stack(columns).astype(np.float32)



def image_mask_to_point_mask(points, image_mask, intrinsics):
    """Project camera-frame cloud points into the raw color image mask."""
    import cv2

    points = np.asarray(points, dtype=np.float64)
    image_mask = np.asarray(image_mask, dtype=bool)
    if points.ndim != 2 or points.shape[1] != 3 or image_mask.ndim != 2:
        raise ValueError('Expected N x 3 points and a 2D image mask')
    matrix = np.asarray(intrinsics['matrix'], dtype=np.float64).reshape(3, 3)
    distortion = np.asarray(intrinsics['distortion'], dtype=np.float64).reshape(-1)
    model = intrinsics['distortion_model']
    if not np.isfinite(matrix).all() or matrix[0, 0] <= 0 or matrix[1, 1] <= 0:
        raise ValueError('Invalid color camera intrinsic matrix')
    projected = np.full((len(points), 2), np.nan, dtype=np.float64)
    valid = np.isfinite(points).all(axis=1) & (points[:, 2] > 0)
    if model == 'equidistant':
        uv, _ = cv2.fisheye.projectPoints(points[valid].reshape(-1, 1, 3), np.zeros(3),
            np.zeros(3), matrix, distortion[:4].reshape(4, 1))
    elif model in ('plumb_bob', 'rational_polynomial', ''):
        uv, _ = cv2.projectPoints(points[valid], np.zeros(3), np.zeros(3), matrix, distortion)
    else:
        raise ValueError(f'Unsupported CameraInfo distortion model: {model!r}')
    projected[valid] = uv.reshape(-1, 2)
    finite_projection = valid & np.isfinite(projected).all(axis=1)
    u = np.full(len(points), -1, dtype=np.int64)
    v = np.full(len(points), -1, dtype=np.int64)
    u[finite_projection] = np.rint(projected[finite_projection, 0]).astype(np.int64)
    v[finite_projection] = np.rint(projected[finite_projection, 1]).astype(np.int64)
    height, width = image_mask.shape
    visible = finite_projection & (u >= 0) & (u < width) & (v >= 0) & (v < height)
    mask = np.zeros(len(points), dtype=bool)
    mask[visible] = image_mask[v[visible], u[visible]]
    return mask


def prepare_cloud(points, *, target_mask=None, voxel_size=.005,
                  max_points=120000, max_depth=2., min_roi_points=50):
    points = np.asarray(points, dtype=np.float32)
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('Expected N x 3 camera points')
    if target_mask is None:
        raise ValueError('A user-selected target mask is required')
    target_mask = np.asarray(target_mask, dtype=bool).reshape(-1)
    if len(target_mask) != len(points):
        raise ValueError('Target mask must have one entry per organized cloud point')
    valid = np.isfinite(points).all(axis=1) & (points[:, 2] > 0) & (points[:, 2] <= max_depth)
    points = points[valid]
    target_mask = target_mask[valid]
    if len(points):
        _, ids = np.unique(np.floor(points / voxel_size).astype(np.int64), axis=0, return_index=True)
        points = points[np.sort(ids)]
        target_mask = target_mask[np.sort(ids)]
    # Cap the full scene (not just the ROI) to bound GPU memory. Deterministic
    # sampling preserves reproducibility; the ROI is rechecked after sampling.
    if len(points) > max_points:
        selected = np.linspace(0, len(points)-1, max_points, dtype=int)
        points = points[selected]
        target_mask = target_mask[selected]
    mask = target_mask
    if np.count_nonzero(mask) < min_roi_points:
        raise ValueError(f'Only {np.count_nonzero(mask)} selected-target points remain; '
                         f'require {min_roi_points}. Expand the selection or check the object view. '
                         'No inference requested.')
    return np.ascontiguousarray(points, dtype=np.float32), mask


def ranked_candidates(candidates, max_opening):
    """Return valid pose indices/candidates in descending score order."""
    valid = []
    for i, c in enumerate(candidates):
        if c.width <= max_opening:
            valid.append((i, c))
    if not valid:
        raise ValueError('No candidate is within the configured gripper opening')
    return sorted(valid, key=lambda pair: pair[1].score, reverse=True)


def verify_fixed_camera(captured, latest, translation_tolerance=.003, angle_tolerance=np.deg2rad(.5)):
    a, b = rigid_transform(captured), rigid_transform(latest)
    shift = np.linalg.norm(a[:3, 3] - b[:3, 3])
    angle = np.arccos(np.clip((np.trace(a[:3, :3].T @ b[:3, :3]) - 1) / 2, -1, 1))
    if shift > translation_tolerance or angle > angle_tolerance:
        raise ValueError(f'Camera TF changed since capture ({shift:.4f} m, {np.rad2deg(angle):.3f} deg); '
                         'capture and plan again')
