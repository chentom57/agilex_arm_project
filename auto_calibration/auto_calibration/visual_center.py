"""Bounded, experimental image-based marker positioning without hand-eye TF."""
import argparse
import math
import subprocess
import time

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import TransformException

from .motion import AutomaticCalibration, CalibrationReadiness

STEP = 0.005
MAX_DISTANCE = 0.03
MAX_STEPS = 20
MAX_AGE = 0.5


def correction(jacobian, error, max_step=STEP):
    """Return a bounded displacement in base coordinates for pixel error."""
    j = np.asarray(jacobian, dtype=float)
    e = np.asarray(error, dtype=float)
    if j.shape != (2, 3) or e.shape != (2,) or not np.isfinite(j).all() or not np.isfinite(e).all():
        raise ValueError('Invalid image Jacobian or target error')
    singular = np.linalg.svd(j, compute_uv=False)
    if singular[-1] < 20.0 or singular[0] / singular[-1] > 20:
        raise ValueError('Image response is too small or ill-conditioned for reliable positioning')
    delta = np.linalg.pinv(j) @ e * 0.5
    length = float(np.linalg.norm(delta))
    if length > max_step:
        delta *= max_step / length
    return delta


class ImageView(Node):
    def __init__(self):
        super().__init__('marker_position_view')
        self.bridge = CvBridge()
        self.image = None
        self.image_received = 0.0
        self.info = None
        self.point = None
        self.create_subscription(Image, '/camera/camera/color/image_raw', self.image_cb, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self.info_cb, qos_profile_sensor_data)

    def image_cb(self, msg):
        self.image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        self.image_received = time.monotonic()

    def info_cb(self, msg):
        self.info = msg

    def click(self, event, x, y, flags, userdata):
        if event == cv2.EVENT_LBUTTONDOWN:
            self.point = (float(x), float(y))

    def tick(self):
        rclpy.spin_once(self, timeout_sec=0.05)
        if self.image is not None:
            view = self.image.copy()
            if self.point is not None:
                cv2.drawMarker(view, tuple(map(int, self.point)), (0, 255, 0), cv2.MARKER_CROSS, 24, 2)
            cv2.imshow('Click target, ENTER to start, ESC to cancel', view)
        return cv2.waitKey(1) & 0xff

    def marker_pixel(self, readiness):
        if self.info is None or self.image is None or time.monotonic() - self.image_received > MAX_AGE:
            raise RuntimeError('Camera image or camera info unavailable or stale')
        try:
            tf = readiness.tf_buffer.lookup_transform('camera_color_optical_frame', 'marker_582', Time())
        except TransformException as exc:
            raise RuntimeError(f'Marker TF unavailable: {exc}') from exc
        age = (readiness.get_clock().now().nanoseconds - (tf.header.stamp.sec * 10**9 + tf.header.stamp.nanosec)) / 1e9
        p = tf.transform.translation
        if age < 0 or age > MAX_AGE or p.z <= 0:
            raise RuntimeError(f'Marker TF invalid or stale ({age:.3f}s)')
        k = self.info.k
        u, v = k[0] * p.x / p.z + k[2], k[4] * p.y / p.z + k[5]
        h, w = self.image.shape[:2]
        if self.info.width != w or self.info.height != h or not (10 <= u < w - 10 and 10 <= v < h - 10):
            raise RuntimeError('Marker outside image margins or image/camera-info size mismatch')
        return np.array([u, v], dtype=float)

    def observe(self, readiness, seconds=1.0):
        deadline = time.monotonic() + seconds
        values = []
        while time.monotonic() < deadline:
            key = self.tick()
            if key in (27, ord('q')):
                raise RuntimeError('Cancelled by user')
            try:
                values.append(self.marker_pixel(readiness))
            except RuntimeError:
                pass
        if len(values) < 3:
            raise RuntimeError('Marker or camera lost during observation; stopping')
        values = np.asarray(values)
        if np.max(np.linalg.norm(values - np.median(values, axis=0), axis=1)) > 5:
            raise RuntimeError('Marker position unstable during observation; stopping')
        return np.median(values, axis=0)


def main():
    parser = argparse.ArgumentParser(description='Experimental bounded visual marker positioning')
    parser.add_argument('--marker-size', type=float, default=0.04)
    args = parser.parse_args()
    if not math.isfinite(args.marker_size) or args.marker_size <= 0:
        parser.error('marker size must be positive')
    rclpy.init()
    tracker = None
    readiness = None
    view = None
    motion = None
    try:
        readiness = CalibrationReadiness()
        view = ImageView()
        if any('aruco_tracker' in name for name in readiness.get_node_names()):
            raise RuntimeError('An ArUco tracker is already running; stop it before starting this session')
        tracker = subprocess.Popen(['ros2', 'run', 'aruco_opencv', 'aruco_tracker_autostart', '--ros-args',
            '-p', 'cam_base_topic:=/camera/camera/color/image_raw', '-p', f'marker_size:={args.marker_size}',
            '-p', 'marker_dict:=ARUCO_ORIGINAL', '-p', 'pose_selector.strategy:=REPROJECTION_ERROR'],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
        cv2.namedWindow('Click target, ENTER to start, ESC to cancel')
        cv2.setMouseCallback('Click target, ENTER to start, ESC to cancel', view.click)
        print('Click the desired marker location in the image, then press ENTER. ESC cancels.', flush=True)
        while rclpy.ok():
            if tracker.poll() is not None:
                raise RuntimeError('ArUco tracker exited; check for an existing tracker or camera problem')
            key = view.tick()
            if key in (27, ord('q')):
                return 0
            if key in (10, 13) and view.point is not None:
                break
        initial_pixel = view.observe(readiness)
        target = np.asarray(view.point)
        h, w = view.image.shape[:2]
        if not (20 <= target[0] < w - 20 and 20 <= target[1] < h - 20):
            raise RuntimeError('Target must be at least 20 pixels inside the image')
        motion = AutomaticCalibration()
        motion.max_planning_retries = 1
        motion.wait_for_joint_states()
        start, orientation = motion.current_pose()
        start = np.asarray(start)
        print('Probe starts: each axis moves up to 5 mm, then returns. Keep area clear.', flush=True)
        columns = []
        actual_displacements = []
        for axis in range(3):
            before = view.observe(readiness)
            current, _ = motion.current_pose()
            if np.linalg.norm(np.asarray(current) - start) > 0.003:
                raise RuntimeError('Robot did not return close enough to probe origin')
            pos = start.copy(); pos[axis] += STEP
            if not motion.plan_and_execute(tuple(pos), orientation, f'probe-{axis}', readiness, diagnose=False):
                raise RuntimeError(f'Cannot plan probe axis {axis}; stopping')
            time.sleep(0.5)
            after = view.observe(readiness)
            actual, _ = motion.current_pose()
            displacement = np.asarray(actual) - np.asarray(current)
            if not 0.002 <= np.linalg.norm(displacement) <= 0.008:
                raise RuntimeError('Unexpected actual probe displacement; stopping')
            columns.append(after - before)
            actual_displacements.append(displacement)
            if not motion.plan_and_execute(tuple(start), orientation, f'probe-return-{axis}', readiness, diagnose=False):
                raise RuntimeError('Cannot plan return after probe; stopping at current position')
            time.sleep(0.5)
            view.observe(readiness)
        displacements = np.column_stack(actual_displacements)
        if np.linalg.cond(displacements) > 5:
            raise RuntimeError('Actual probe displacements are poorly conditioned; stopping')
        jac = np.column_stack(columns) @ np.linalg.inv(displacements)
        print(f'Estimated image Jacobian (pixels/metre):\n{jac}', flush=True)
        last_error = None
        increasing = 0
        for i in range(MAX_STEPS):
            pixel = view.observe(readiness)
            error = target - pixel
            print(f'Step {i}: marker={pixel.round(1)}, target={target.round(1)}, error={np.linalg.norm(error):.1f} px', flush=True)
            error_norm = float(np.linalg.norm(error))
            if last_error is not None and error_norm > last_error + 3:
                increasing += 1
            else:
                increasing = 0
            if increasing >= 2:
                raise RuntimeError('Image error increased twice; stopping')
            last_error = error_norm
            if error_norm <= 15:
                print('Marker reached target tolerance.', flush=True)
                return 0
            current, _ = motion.current_pose()
            pos = np.asarray(current) + correction(jac, error)
            if np.linalg.norm(pos - start) > MAX_DISTANCE:
                raise RuntimeError('Position limit exceeded; stopping')
            if not motion.plan_and_execute(tuple(pos), orientation, f'visual-{i}', readiness, diagnose=False):
                raise RuntimeError('Cannot plan next correction; stopping')
            time.sleep(0.5)
        raise RuntimeError('Maximum correction steps reached')
    except (Exception, KeyboardInterrupt) as exc:
        print(f'Visual positioning stopped: {exc}', flush=True)
        return 1
    finally:
        if tracker is not None and tracker.poll() is None:
            import os, signal
            os.killpg(tracker.pid, signal.SIGINT)
            try:
                tracker.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(tracker.pid, signal.SIGTERM)
        if view is not None:
            view.destroy_node()
        if readiness is not None:
            readiness.destroy_node()
        cv2.destroyAllWindows()
        if motion is not None:
            motion.shutdown()
        if rclpy.ok():
            rclpy.shutdown()
