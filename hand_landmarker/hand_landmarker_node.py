#!/usr/bin/env python3
"""Display hand detection and, when available, aligned-depth 3D points. No robot control."""
import os
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.duration import Duration
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped, PoseArray, Pose
from visualization_msgs.msg import Marker
from cv_bridge import CvBridge
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_point
from mediapipe.tasks import python
from mediapipe.tasks.python import vision
import mediapipe as mp


class HandNode(Node):
    def __init__(self):
        super().__init__('hand_landmarker')
        defaults = {'color_topic': '/camera/camera/color/image_raw', 'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw', 'info_topic': '/camera/camera/color/camera_info', 'target_frame': 'base_link', 'model': os.path.expanduser('~/venvs/hand_landmarker/models/hand_landmarker.task'), 'max_age': 0.15, 'max_rate': 6.0}
        for key, value in defaults.items(): self.declare_parameter(key, value)
        self.bridge = CvBridge(); self.depth = None; self.info = None; self.last = 0.; self.last_warning = {}
        self.tf = Buffer(); self.listener = TransformListener(self.tf, self)
        self.detector = vision.HandLandmarker.create_from_options(vision.HandLandmarkerOptions(base_options=python.BaseOptions(model_asset_path=self.p('model')), num_hands=2))
        self.pub = self.create_publisher(Image, '/hand_landmarker/image', 1)
        self.point_pub = self.create_publisher(PointStamped, '/hand_landmarker/palm', 1)
        self.mark_pub = self.create_publisher(Marker, '/hand_landmarker/marker', 1)
        # All 21 landmarks of every hand, in target_frame (for automatic release on touch).
        self.points_pub = self.create_publisher(PoseArray, '/hand_landmarker/points', 1)
        self.create_subscription(Image, self.p('color_topic'), self.color, qos_profile_sensor_data)
        self.create_subscription(Image, self.p('depth_topic'), self.on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, self.p('info_topic'), self.on_info, qos_profile_sensor_data)
        self.get_logger().info('Hand detection started. Visualization only; no robot commands.')

    def p(self, name): return self.get_parameter(name).value
    def warn(self, key, msg):
        now = time.monotonic()
        if now - self.last_warning.get(key, 0) > 5:
            self.get_logger().warn(msg); self.last_warning[key] = now
    def on_depth(self, msg): self.depth = msg
    def on_info(self, msg): self.info = msg
    def color(self, msg):
        now = time.monotonic()
        if now - self.last < 1.0 / max(self.p('max_rate'), 0.1): return
        self.last = now
        try:
            bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
            result = self.detector.detect(mp.Image(image_format=mp.ImageFormat.SRGB, data=cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)))
            h, w = bgr.shape[:2]
            self.publish_hand_points(msg, [[(int(pt.x*w), int(pt.y*h)) for pt in hand]
                                           for hand in result.hand_landmarks], w, h)
            for i, hand in enumerate(result.hand_landmarks):
                for pt in hand: cv2.circle(bgr, (int(pt.x*w), int(pt.y*h)), 3, (0, 255, 0), -1)
                # Palm center from stable palm joints, not fingertip depth.
                u = int(sum(hand[j].x for j in (0, 5, 9, 13, 17)) / 5 * w)
                v = int(sum(hand[j].y for j in (0, 5, 9, 13, 17)) / 5 * h)
                cv2.circle(bgr, (u,v), 7, (0,0,255), 2)
                if i == 0: self.publish_point(msg, u, v, w, h)
            output = self.bridge.cv2_to_imgmsg(bgr, 'bgr8'); output.header = msg.header; self.pub.publish(output)
        except Exception as exc: self.warn('image', f'Image processing failed: {exc}')
    def publish_hand_points(self, color, hands, w, h):
        """Publish every landmark with valid depth as a PoseArray (empty if no hand)."""
        out = PoseArray(); out.header.stamp = color.header.stamp; out.header.frame_id = self.p('target_frame')
        depth, info = self.depth, self.info
        if hands and depth is not None and info is not None and depth.width == w and depth.height == h:
            dt = abs((depth.header.stamp.sec-color.header.stamp.sec) + (depth.header.stamp.nanosec-color.header.stamp.nanosec)*1e-9)
            scale = 0.001 if depth.encoding in ('16UC1', 'mono16') else 1.0 if depth.encoding == '32FC1' else None
            if dt > self.p('max_age') or scale is None or info.k[0] <= 0:
                return
            try:
                transform = self.tf.lookup_transform(self.p('target_frame'), color.header.frame_id,
                                                     Time.from_msg(color.header.stamp), timeout=Duration(seconds=0.05))
            except Exception:
                return
            d = self.bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough')
            fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
            for hand in hands:
                for u, v in hand:
                    if not (0 <= u < w and 0 <= v < h):
                        continue
                    patch = d[max(0,v-2):min(h,v+3), max(0,u-2):min(w,u+3)]
                    valid = patch[np.isfinite(patch) & (patch > 0)]
                    if valid.size < 3:
                        continue
                    z = float(np.median(valid))*scale
                    pt = PointStamped(); pt.header = color.header
                    pt.point.x = (u-cx)*z/fx; pt.point.y = (v-cy)*z/fy; pt.point.z = z
                    pt = do_transform_point(pt, transform)
                    pose = Pose(); pose.position = pt.point; pose.orientation.w = 1.0
                    out.poses.append(pose)
        self.points_pub.publish(out)

    def publish_point(self, color, u, v, w, h):
        depth, info = self.depth, self.info
        if depth is None or info is None:
            self.warn('depth', 'Waiting for aligned depth and color camera info; 2D detection still works.'); return
        dt = abs((depth.header.stamp.sec-color.header.stamp.sec) + (depth.header.stamp.nanosec-color.header.stamp.nanosec)*1e-9)
        if dt > self.p('max_age') or depth.header.frame_id != color.header.frame_id or info.header.frame_id != color.header.frame_id or depth.width != w or depth.height != h or info.width != w or info.height != h:
            self.warn('sync', 'Color/depth not aligned, frames differ, or timestamps are too far apart.'); return
        d = self.bridge.imgmsg_to_cv2(depth, desired_encoding='passthrough')
        patch = d[max(0,v-2):min(h,v+3),max(0,u-2):min(w,u+3)]
        scale = 0.001 if depth.encoding in ('16UC1', 'mono16') else 1.0 if depth.encoding == '32FC1' else None
        if scale is None: self.warn('encoding', f'Unsupported depth encoding: {depth.encoding}'); return
        valid = patch[np.isfinite(patch) & (patch > 0)]
        if valid.size < 5: self.warn('invalid', 'No reliable depth at palm center.'); return
        z = float(np.median(valid))*scale; fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        if fx <= 0 or fy <= 0: return
        point = PointStamped(); point.header = color.header; point.point.x = (u-cx)*z/fx; point.point.y = (v-cy)*z/fy; point.point.z = z
        try:
            transform = self.tf.lookup_transform(self.p('target_frame'), color.header.frame_id, Time.from_msg(color.header.stamp), timeout=Duration(seconds=0.05))
            point = do_transform_point(point, transform)
        except Exception as exc: self.warn('tf', f'Cannot transform hand point to {self.p("target_frame")}: {exc}'); return
        self.point_pub.publish(point)
        marker = Marker(); marker.header = point.header; marker.ns = 'hand_palm'; marker.id = 0; marker.type = Marker.SPHERE; marker.action = Marker.ADD
        marker.pose.position = point.point; marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.02
        marker.color.r = 1.0; marker.color.g = 0.3; marker.color.b = 0.0; marker.color.a = 0.9
        marker.lifetime = Duration(seconds=0.5).to_msg(); self.mark_pub.publish(marker)


def main():
    rclpy.init(); node = HandNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally: node.detector.close(); node.destroy_node(); rclpy.shutdown()
if __name__ == '__main__': main()
