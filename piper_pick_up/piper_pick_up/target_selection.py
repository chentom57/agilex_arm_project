"""Persistent OpenCV operator GUI for target selection and gripper decisions."""

import threading
import time
from collections import deque

import numpy as np
from sensor_msgs.msg import Image
from geometry_msgs.msg import PointStamped, PoseArray
from rclpy.qos import qos_profile_sensor_data

from .camera_capture import decode_color_image


class OperatorGUI:
    """Keep the live camera window open through picking and release approval."""

    def __init__(self, app):
        import cv2

        self.cv2 = cv2
        self.app = app
        self.window = 'Piper H Pick and Release'
        self.hand_capture_window = 'Captured hand'
        self.hand_capture_open = False
        self.latest = [None]
        self.hand_image = None
        self.hand_point = None
        self.hand_image_time = 0.0
        self.hand_point_time = 0.0
        self.hand_history = deque(maxlen=100)
        self.hand_points = None
        self.hand_points_time = 0.0
        self.current_image = None
        self.lock = threading.Lock()
        self.corners = []
        self.cursor = [0, 0]
        self.buttons = []
        self.action = None
        self.mode = 'select'
        self.closed = False
        self.plan_details = []
        self.subscription = app.node.create_subscription(
            Image, app.settings['color_image_topic'], self._image_callback,
            qos_profile_sensor_data)
        self.hand_image_sub = app.node.create_subscription(
            Image, '/hand_landmarker/image', self._hand_image_callback, 1)
        self.hand_point_sub = app.node.create_subscription(
            PointStamped, '/hand_landmarker/palm', self._hand_point_callback, 1)
        self.hand_points_sub = app.node.create_subscription(
            PoseArray, '/hand_landmarker/points', self._hand_points_callback, 1)
        cv2.namedWindow(self.window, cv2.WINDOW_AUTOSIZE)
        cv2.setMouseCallback(self.window, self._mouse_callback)

    def _image_callback(self, msg):
        with self.lock:
            self.latest[0] = msg

    def _hand_image_callback(self, msg):
        with self.lock:
            self.hand_image = msg
            self.hand_image_time = time.monotonic()

    def _hand_point_callback(self, msg):
        with self.lock:
            self.hand_point = msg
            self.hand_point_time = time.monotonic()
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            self.hand_history.append((self.hand_point_time, stamp, msg.header.frame_id,
                                      (msg.point.x, msg.point.y, msg.point.z)))

    def _hand_points_callback(self, msg):
        with self.lock:
            self.hand_points = msg
            self.hand_points_time = time.monotonic()

    def touch_count(self):
        """Hand landmarks within touch_distance of tcp_link (= the held object); None if unknown."""
        from rclpy.time import Time
        with self.lock:
            msg, received = self.hand_points, self.hand_points_time
        if msg is None or time.monotonic() - received > 0.5 or msg.header.frame_id != self.app.base_frame:
            return None
        try:
            t = self.app.tf_buffer.lookup_transform(self.app.base_frame, self.app.tool_link, Time()).transform.translation
        except Exception:  # noqa: BLE001
            return None
        if not msg.poses:
            return 0
        pts = np.array([[p.position.x, p.position.y, p.position.z] for p in msg.poses])
        return int(np.sum(np.linalg.norm(pts - [t.x, t.y, t.z], axis=1) < self.app.settings['touch_distance']))

    def _mouse_callback(self, event, x, y, flags, userdata):
        self.cursor[:] = [x, y]
        if event != self.cv2.EVENT_LBUTTONDOWN:
            if event == self.cv2.EVENT_RBUTTONDOWN and self.mode == 'select' and self.corners:
                self.corners.pop()
            return
        if self.mode == 'select':
            if self.current_image is not None and len(self.corners) < 2:
                self.corners.append((x, y))
            return
        for x0, y0, x1, y1, value in self.buttons:
            if x0 <= x <= x1 and y0 <= y <= y1:
                self.action = value
                return

    def _update_image(self):
        with self.lock:
            msg = self.latest[0]
        if msg is not None:
            self.current_image = decode_color_image(msg)

    def _render(self, prompt, buttons=()):
        cv2 = self.cv2
        self._update_image()
        if self.current_image is None:
            image = np.zeros((480, 640, 3), dtype=np.uint8)
            cv2.putText(image, 'Waiting for live color image...', (18, 44),
                        cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 255, 255), 2, cv2.LINE_AA)
        else:
            image = self.current_image.copy()
            with self.lock:
                hand_image, hand_time = self.hand_image, self.hand_image_time
                hand_point, point_time = self.hand_point, self.hand_point_time
            if hand_image is not None and time.monotonic() - hand_time < 1.0:
                annotated = decode_color_image(hand_image)
                if annotated.shape == image.shape:
                    image = annotated.copy()
            hand_status = 'HAND: waiting for fresh 3D position'
            if hand_point is not None and time.monotonic() - point_time < 1.0:
                p = hand_point.point
                hand_status = f'HAND {hand_point.header.frame_id}: {p.x:+.3f} {p.y:+.3f} {p.z:+.3f} m (preview)'
            cv2.putText(image, hand_status, (12, image.shape[0] - 72),
                        cv2.FONT_HERSHEY_SIMPLEX, .45, (255, 255, 0), 1, cv2.LINE_AA)
        if self.mode == 'select' and self.corners:
            end = self.corners[1] if len(self.corners) == 2 else tuple(self.cursor)
            cv2.rectangle(image, self.corners[0], end, (255, 220, 0), 2)
            cv2.circle(image, self.corners[0], 4, (255, 40, 40), -1)
            if len(self.corners) == 2:
                cv2.circle(image, self.corners[1], 4, (255, 40, 40), -1)
        panel_height = 38 + 25 * len(self.plan_details) if self.plan_details else 68
        cv2.rectangle(image, (0, 0), (image.shape[1], panel_height), (25, 25, 25), -1)
        cv2.putText(image, prompt, (12, 27), cv2.FONT_HERSHEY_SIMPLEX,
                    .58, (255, 255, 255), 2, cv2.LINE_AA)
        for index, line in enumerate(self.plan_details):
            cv2.putText(image, line, (12, 54 + 25 * index),
                        cv2.FONT_HERSHEY_SIMPLEX, .48, (230, 230, 230), 1, cv2.LINE_AA)
        if not buttons:
            return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)

        self.buttons = []
        height, width = image.shape[:2]
        gap, margin, button_height = 12, 12, 48
        count = len(buttons)
        button_width = (width - 2 * margin - gap * (count - 1)) // count
        top = max(72, height - button_height - margin)
        for index, (label, value) in enumerate(buttons):
            left = margin + index * (button_width + gap)
            right = left + button_width
            self.buttons.append((left, top, right, top + button_height, value))
            cv2.rectangle(image, (left, top), (right, top + button_height),
                          (40, 140, 40) if index == 0 else (90, 75, 65), -1)
            cv2.rectangle(image, (left, top), (right, top + button_height),
                          (235, 235, 235), 1)
            text_size = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, .52, 1)[0]
            tx = left + max(5, (button_width - text_size[0]) // 2)
            ty = top + (button_height + text_size[1]) // 2
            cv2.putText(image, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX,
                        .52, (255, 255, 255), 1, cv2.LINE_AA)
        return cv2.cvtColor(image, cv2.COLOR_RGB2BGR)

    def _window_is_open(self):
        try:
            return self.cv2.getWindowProperty(self.window, self.cv2.WND_PROP_VISIBLE) >= 1
        except self.cv2.error:
            return False

    def _pump(self, prompt, buttons=()):
        self.cv2.imshow(self.window, self._render(prompt, buttons))
        key = self.cv2.waitKey(30) & 0xFF
        if key == 27 or not self._window_is_open():
            return 'cancel'
        return key

    def select_target_rectangle(self):
        """Return a selected mask while leaving the GUI window open."""
        self.mode = 'select'
        self.corners.clear()
        while True:
            key = self._pump('LIVE | Click two opposite corners; Enter accepts; U undo; R reset; Esc cancels')
            if key == 'cancel':
                return None
            if key in (10, 13) and len(self.corners) == 2 and self.current_image is not None:
                x0, x1 = sorted((self.corners[0][0], self.corners[1][0]))
                y0, y1 = sorted((self.corners[0][1], self.corners[1][1]))
                if x0 == x1 or y0 == y1:
                    continue
                mask = np.zeros(self.current_image.shape[:2], dtype=np.uint8)
                self.cv2.rectangle(mask, (x0, y0), (x1, y1), 1, thickness=-1)
                self.mode = 'idle'
                return mask.astype(bool)
            if key in (ord('u'), ord('U'), 8, 127) and self.corners:
                self.corners.pop()
            elif key in (ord('r'), ord('R')):
                self.corners.clear()

    def confirm_candidate_preview(self):
        """Pause so the operator can inspect the top candidates in RViz."""
        self.mode = 'buttons'
        self.action = None
        choices = (('CONTINUE PLANNING', 'yes'), ('CANCEL', 'no'))
        while self.action is None:
            event = self._pump('Review top 10 grasps in RViz | Continue or cancel', choices)
            if event == 'cancel':
                return False
            if event in (ord('y'), ord('Y')):
                self.action = 'yes'
            elif event in (ord('n'), ord('N')):
                self.action = 'no'
        return self.action == 'yes'

    @staticmethod
    def format_plan_details(selected):
        xyz = selected['xyz_m']
        rpy = selected['rpy_deg']
        return [
            f"Score rank #{selected['score_rank']} | feasible rank #{selected['feasible_rank']} | ID {selected['candidate_id']}",
            f"Score {selected['score']:.4f} | width {selected['width_m']:.3f} m",
            f"TCP XYZ ({selected['frame']}, m): {xyz[0]:+.3f} {xyz[1]:+.3f} {xyz[2]:+.3f}",
            f"TCP RPY ({selected['frame']}, deg): {rpy[0]:+.1f} {rpy[1]:+.1f} {rpy[2]:+.1f}",
        ]

    def show_plan_only_result(self, selected):
        self.mode = 'buttons'
        self.action = None
        self.plan_details = self.format_plan_details(selected)
        try:
            while self.action is None:
                event = self._pump('PLAN ONLY | Review result, then close', (('CLOSE', 'close'),))
                if event == 'cancel' or event in (10, 13):
                    return
        finally:
            self.plan_details = []

    def confirm_execution(self, selected):
        """Show the selected pose before sending arm or gripper commands."""
        self.plan_details = self.format_plan_details(selected)
        self.mode = 'buttons'
        self.action = None
        choices = (('EXECUTE PICK', 'yes'), ('CANCEL', 'no'))
        while self.action is None:
            event = self._pump('Plan ready | Click EXECUTE PICK or CANCEL', choices)
            if event == 'cancel':
                self.plan_details = []
                return False
            if event in (ord('y'), ord('Y')):
                self.action = 'yes'
            elif event in (ord('n'), ord('N')):
                self.action = 'no'
        result = self.action == 'yes'
        self.plan_details = []
        return result

    def run_interruptible(self, operation):
        """Keep UI responsive; stop requests abort the task, not safety-rated E-stop."""
        from .stop_control import request_stop
        stopped = threading.Event()
        finished = threading.Event()
        stop_finished = threading.Event()
        outcome = {}

        def run():
            try:
                outcome['result'] = operation(stopped)
            except BaseException as exc:
                outcome['error'] = exc
            finally:
                finished.set()

        def stop():
            try:
                for message in request_stop():
                    print('STOP:', message, flush=True)
            except Exception as exc:
                print(f'STOP request failed: {exc}', flush=True)
            finally:
                stop_finished.set()

        def request():
            if not stopped.is_set():
                stopped.set()
                print('STOP requested: aborting task; verify the arm has stopped.', flush=True)
                threading.Thread(target=stop, daemon=True).start()

        self.mode = 'buttons'
        self.action = None
        worker = threading.Thread(target=run, daemon=True)
        worker.start()
        try:
            while not finished.is_set() or (stopped.is_set() and not stop_finished.is_set()):
                event = self._pump('RUNNING | STOP TASK or press S', (('STOP TASK', 'stop'),))
                if self.action == 'stop' or event == 'cancel' or event in (ord('s'), ord('S')):
                    request()
        except BaseException:
            request()
            stop_finished.wait(10.0)
            raise
        worker.join()
        self.action = None
        if stopped.is_set():
            print('Task aborted. No automatic resume; check the arm and control gate.', flush=True)
            return False
        if 'error' in outcome:
            raise outcome['error']
        return outcome.get('result', False)

    def fresh_hand(self):
        """Return a recent finite hand point in the robot base frame."""
        import copy
        settings = self.app.settings
        now = time.monotonic()
        ros_now = self.app.node.get_clock().now().nanoseconds * 1e-9
        max_age = float(settings['handover_max_sample_age'])
        with self.lock:
            point = copy.deepcopy(self.hand_point)
            received = self.hand_point_time
        if point is None or now - received > max_age:
            return None, 'No recent 3D hand position'
        stamp = point.header.stamp.sec + point.header.stamp.nanosec * 1e-9
        if point.header.frame_id != self.app.base_frame or stamp <= 0 or not 0 <= ros_now - stamp <= max_age:
            return None, 'Hand frame or timestamp invalid'
        xyz = np.array([point.point.x, point.point.y, point.point.z])
        if not np.isfinite(xyz).all():
            return None, 'Invalid hand coordinates'
        return point, 'Hand detected'

    def capture_hand_target(self):
        """Count down five seconds and capture a fresh hand point; retry if unavailable."""
        import math
        self.mode = 'buttons'
        self.action = None
        with self.lock:
            self.hand_history.clear()
            self.hand_point = None
        choices = (('ABORT / KEEP CLOSED', 'abort'),)
        deadline = time.monotonic() + 5.0
        while True:
            point, status = self.fresh_hand()
            remaining = max(0, math.ceil(deadline - time.monotonic()))
            event = self._pump(f'HAND: {status} | Capture in {remaining}s', choices)
            if event == 'cancel' or self.action == 'abort':
                return None
            if time.monotonic() >= deadline:
                point, status = self.fresh_hand()
                if point is not None:
                    self.show_hand_capture(point)
                    print('Fresh hand position captured after countdown.', flush=True)
                    return point
                print(f'Capture skipped: {status}. Retrying in 5 seconds.', flush=True)
                deadline = time.monotonic() + 5.0

    def show_hand_capture(self, point):
        """Show the matching annotated image at capture time, if still available."""
        from pathlib import Path
        from datetime import datetime
        with self.lock:
            msg = self.hand_image
        if msg is None:
            print('Hand captured, but no annotated image is available for the screenshot.', flush=True)
            return
        image_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        point_stamp = point.header.stamp.sec + point.header.stamp.nanosec * 1e-9
        if image_stamp <= 0 or abs(image_stamp - point_stamp) > 0.20:
            print('Hand captured, but image timestamp does not match the position; screenshot skipped.', flush=True)
            return
        image = decode_color_image(msg)
        bgr = self.cv2.cvtColor(image, self.cv2.COLOR_RGB2BGR)
        p = point.point
        self.cv2.putText(bgr, f'Captured palm {point.header.frame_id}: {p.x:+.3f} {p.y:+.3f} {p.z:+.3f} m',
                         (10, 25), self.cv2.FONT_HERSHEY_SIMPLEX, .45, (0, 255, 255), 1, self.cv2.LINE_AA)
        try:
            folder = Path.home() / '.ros' / 'hand_captures'
            folder.mkdir(parents=True, exist_ok=True)
            path = folder / f"hand_{datetime.now().strftime('%Y%m%d_%H%M%S_%f')}.png"
            if self.cv2.imwrite(str(path), bgr):
                print(f'Hand capture screenshot: {path}', flush=True)
            else:
                print('Could not save hand capture screenshot.', flush=True)
        except OSError as exc:
            print(f'Could not save hand capture screenshot: {exc}', flush=True)
        self.cv2.imshow(self.hand_capture_window, bgr)
        self.cv2.waitKey(1)
        self.hand_capture_open = True

    def validate_hand_before_execution(self, captured):
        point, reason = self.fresh_hand()
        if point is None:
            return False, reason
        if point.header.frame_id != captured.header.frame_id:
            return False, 'Hand frame changed'
        delta = np.array([point.point.x - captured.point.x, point.point.y - captured.point.y,
                          point.point.z - captured.point.z])
        if np.linalg.norm(delta) > self.app.settings['handover_max_shift']:
            return False, f'Hand moved {np.linalg.norm(delta):.3f} m since capture'
        return True, 'Hand is fresh and close to captured point'

    def confirm_release(self):
        """Hold until released. release_mode 'auto': open when hand points touch the object
        (touch_points within touch_distance of tcp_link for touch_hold_seconds); the buttons
        always work. release_mode 'button': buttons only."""
        self.mode = 'buttons'
        self.action = None
        choices = (('OPEN GRIPPER / RELEASE', 'release'), ('ABORT / KEEP CLOSED', 'abort'))
        s = self.app.settings
        auto = s['release_mode'] == 'auto'
        touch_since, last_print, near_at = None, 0.0, None
        hidden_window = float(s['hidden_hand_seconds'])
        while self.action is None:
            prompt = 'AT DELIVERY | RELEASE or ABORT'
            if auto:
                n = self.touch_count()
                now = time.monotonic()
                if n is not None and n >= 1:
                    near_at = now                   # hand seen at the object
                # A hand gripping the object often hides itself from the camera (n unknown).
                # Hidden right after being seen at the object counts as holding; a hand that
                # moves away is seen with 0 points first, which clears near_at's effect.
                hidden_holding = (n is None and near_at is not None
                                  and now - near_at < hidden_window)
                if n == 0:
                    near_at = None
                touching = (n is not None and n >= s['touch_points']) or hidden_holding
                touch_since = (touch_since or now) if touching else None
                held = 0.0 if touch_since is None else now - touch_since
                prompt = (f"AUTO RELEASE | hand points on object: {'?' if n is None else n}"
                          f" | held {held:.1f}/{s['touch_hold_seconds']:.1f} s | or press a button")
                if now - last_print > 3.0:
                    last_print = now
                    print(f"Holding: hand points on the object {'unknown' if n is None else n}", flush=True)
                if touching and held >= s['touch_hold_seconds']:
                    what = 'hand hidden behind the object' if n is None else f'{n} hand points'
                    print(f'A hand is holding the object ({what} for {held:.1f} s): releasing.', flush=True)
                    self.action = 'release'
                    break
            event = self._pump(prompt, choices)
            if event == 'cancel':
                return False
            if event in (ord('o'), ord('O')):
                self.action = 'release'
            elif event in (ord('q'), ord('Q')):
                self.action = 'abort'
        return self.action == 'release'

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.app.node.destroy_subscription(self.subscription)
        self.app.node.destroy_subscription(self.hand_image_sub)
        self.app.node.destroy_subscription(self.hand_point_sub)
        try:
            self.cv2.destroyWindow(self.window)
            if self.hand_capture_open:
                self.cv2.destroyWindow(self.hand_capture_window)
            self.cv2.waitKey(1)
        except self.cv2.error:
            pass
