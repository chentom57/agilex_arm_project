import os
import pathlib
import math
import time as wall_time
from typing import Optional

import easy_handeye2_msgs.msg
import tf2_ros
import yaml
from tf2_ros import Buffer, TransformListener
from rosidl_runtime_py import message_to_yaml, set_message_fields
from easy_handeye2_msgs.msg import Sample, SampleList
import rclpy
from rclpy.time import Duration, Time

from easy_handeye2 import SAMPLES_DIRECTORY
from easy_handeye2.handeye_calibration import HandeyeCalibrationParameters


class HandeyeSampler:
    """
    Manages the samples acquired from tf.
    """

    def __init__(self, node: rclpy.node.Node, handeye_parameters: HandeyeCalibrationParameters):
        self.node = node
        self.handeye_parameters = handeye_parameters

        # tf structures
        self.tfBuffer: tf2_ros.Buffer = Buffer(cache_time=Duration(seconds=2), node=node)
        """
        used to get transforms to build each sample
        """
        self.tfListener: tf2_ros.TransformListener = TransformListener(self.tfBuffer, self.node, spin_thread=True)
        """
        used to get transforms to build each sample
        """
        # internal input data
        self.samples: SampleList = SampleList()
        """
        list of acquired samples
        """

        # Diagnostic-only observation window at every requested calibration pose.
        # Keep the stored calibration sample as the final observation to avoid
        # changing the calibration math until real-run stability is measured.
        self.diagnostic_observation_count = 10
        self.diagnostic_observation_interval = 0.1
        self.diagnostic_translation_inlier_threshold = 0.008
        self.diagnostic_rotation_inlier_threshold_degrees = 8.0
        self.diagnostic_minimum_inlier_count = 9

    @staticmethod
    def _stamp_seconds(header) -> float:
        return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9

    @staticmethod
    def _format_transform(transform) -> str:
        t = transform.translation
        q = transform.rotation
        return (f't=({t.x:.6f}, {t.y:.6f}, {t.z:.6f}) m, '
                f'q=({q.x:.6f}, {q.y:.6f}, {q.z:.6f}, {q.w:.6f})')

    @staticmethod
    def _position_distance(first, second) -> float:
        dx = first.translation.x - second.translation.x
        dy = first.translation.y - second.translation.y
        dz = first.translation.z - second.translation.z
        return math.sqrt(dx * dx + dy * dy + dz * dz)

    @staticmethod
    def _rotation_distance_degrees(first, second) -> float:
        qa = first.rotation
        qb = second.rotation
        dot = abs(qa.x * qb.x + qa.y * qb.y + qa.z * qb.z + qa.w * qb.w)
        dot = min(1.0, max(0.0, dot))
        return math.degrees(2.0 * math.acos(dot))

    @staticmethod
    def _max_pairwise_position_delta(transforms) -> float:
        return max((HandeyeSampler._position_distance(a, b)
                    for i, a in enumerate(transforms)
                    for b in transforms[i + 1:]), default=0.0)

    @staticmethod
    def _max_pairwise_rotation_delta_degrees(transforms) -> float:
        return max((HandeyeSampler._rotation_distance_degrees(a, b)
                    for i, a in enumerate(transforms)
                    for b in transforms[i + 1:]), default=0.0)

    def _select_marker_medoid(self, observations):
        """Select an observed robot/marker pair supported by the largest pose cluster."""
        tracking_transforms = [item.tracking for item in observations]
        candidates = []
        for candidate_index, candidate in enumerate(tracking_transforms):
            support = 0
            score = 0.0
            for other in tracking_transforms:
                position_delta = self._position_distance(candidate, other)
                rotation_delta = self._rotation_distance_degrees(candidate, other)
                if (position_delta <= self.diagnostic_translation_inlier_threshold
                        and rotation_delta <= self.diagnostic_rotation_inlier_threshold_degrees):
                    support += 1
                score += (
                    (position_delta / self.diagnostic_translation_inlier_threshold) ** 2
                    + (rotation_delta / self.diagnostic_rotation_inlier_threshold_degrees) ** 2
                )
            candidates.append((support, score, candidate_index))

        # Prefer the largest inlier cluster; break ties with the geometric medoid.
        support, _, selected_index = min(candidates, key=lambda item: (-item[0], item[1]))
        return selected_index, support

    def wait_for_tf_init(self) -> bool:
        """
        Waits until all needed frames are present in tf.
        """
        base_frame = self.handeye_parameters.robot_base_frame
        effector_frame = self.handeye_parameters.robot_effector_frame
        camera_frame = self.handeye_parameters.tracking_base_frame
        marker_frame = self.handeye_parameters.tracking_marker_frame
        self.node.get_logger().info('Checking that the expected transforms are available in tf')
        self.node.get_logger().info(f'Robot transform: {base_frame} -> {effector_frame}')
        self.node.get_logger().info(f'Tracking transform: {camera_frame} -> {marker_frame}')
        try:
            self.tfBuffer.lookup_transform(base_frame, effector_frame, Time(), Duration(seconds=10))
        except tf2_ros.TransformException as e:
            self.node.get_logger().error(
                'The specified tf frames for the robot base and hand do not seem to be connected')
            self.node.get_logger().error('Run the following command and check its output:')
            self.node.get_logger().error(f'ros2 run tf2_ros tf2_echo {base_frame} {effector_frame}')
            self.node.get_logger().error(
                f'You may need to correct the base_frame or effector_frame argument passed to the easy_handeye2 launch file')
            self.node.get_logger().error(f'Underlying tf exception: {e}')
            return False

        try:
            self.tfBuffer.lookup_transform(camera_frame, marker_frame, Time(), Duration(seconds=10))
        except tf2_ros.TransformException as e:
            self.node.get_logger().error(
                'The specified tf frames for the tracking system base/camera and marker do not seem to be connected')
            self.node.get_logger().error('Run the following command and check its output:')
            self.node.get_logger().error(f'ros2 run tf2_ros tf2_echo {camera_frame} {marker_frame}')
            self.node.get_logger().error(
                f'You may need to correct the base_frame or effector_frame argument passed to the easy_handeye2 launch file')
            self.node.get_logger().error(f'Underlying tf exception: {e}')
            return False

        self.node.get_logger().info('All expected transforms are available on tf; ready to take samples')
        return True

    def _get_transforms(self, time: Optional[rclpy.time.Time] = None,
                        log_diagnostics: bool = True) -> Sample | None:
        """
        Samples the transforms at the given time.
        """
        if time is None:
            time = self.node.get_clock().now() - rclpy.time.Duration(nanoseconds=200000000)
        query_time = time.nanoseconds * 1e-9

        # here we trick the library (it is actually made for eye_in_hand only). Trust me, I'm an engineer
        try:
            if self.handeye_parameters.calibration_type == 'eye_in_hand':
                robot = self.tfBuffer.lookup_transform(self.handeye_parameters.robot_base_frame,
                                                       self.handeye_parameters.robot_effector_frame, time,
                                                       Duration(seconds=1))
            else:
                robot = self.tfBuffer.lookup_transform(self.handeye_parameters.robot_effector_frame,
                                                       self.handeye_parameters.robot_base_frame, time,
                                                       Duration(seconds=1))
            tracking = self.tfBuffer.lookup_transform(self.handeye_parameters.tracking_base_frame,
                                                      self.handeye_parameters.tracking_marker_frame, time,
                                                      Duration(seconds=1))
        except tf2_ros.TransformException as e:
            self.node.get_logger().warning(f'Robot/marker TF unavailable; no sample taken: {e}')
            return None

        ret = Sample()
        ret.robot = robot.transform
        ret.tracking = tracking.transform

        robot_stamp = self._stamp_seconds(robot.header)
        tracking_stamp = self._stamp_seconds(tracking.header)
        if log_diagnostics:
            self.node.get_logger().info(
                'Sample TF diagnostics: '
                f'query_time={query_time:.9f}, '
                f'robot={robot.header.frame_id} -> {robot.child_frame_id} '
                f'[stamp={robot_stamp:.9f}, age={query_time - robot_stamp:+.6f}s], '
                f'{self._format_transform(robot.transform)}; '
                f'tracking={tracking.header.frame_id} -> {tracking.child_frame_id} '
                f'[stamp={tracking_stamp:.9f}, age={query_time - tracking_stamp:+.6f}s], '
                f'{self._format_transform(tracking.transform)}; '
                f'robot_tracking_stamp_skew={abs(robot_stamp - tracking_stamp):.6f}s'
            )
        return ret

    def current_transforms(self) -> Sample | None:
        return self._get_transforms()

    def take_sample(self) -> bool:
        """
        Samples the transformations and appends the sample to the list.
        """
        try:
            next_index = len(self.samples.samples) + 1
            self.node.get_logger().info(
                f'Taking calibration sample {next_index}; '
                f'robot_frame={self.handeye_parameters.robot_base_frame} -> '
                f'{self.handeye_parameters.robot_effector_frame}; '
                f'tracking_frame={self.handeye_parameters.tracking_base_frame} -> '
                f'{self.handeye_parameters.tracking_marker_frame}'
            )
            observations = []
            started = wall_time.monotonic()
            for observation_index in range(self.diagnostic_observation_count):
                observation = self._get_transforms(log_diagnostics=False)
                if observation is not None:
                    observations.append(observation)
                    elapsed = wall_time.monotonic() - started
                    self.node.get_logger().info(
                        f'Sample {next_index} stability observation '
                        f'{observation_index + 1}/{self.diagnostic_observation_count} '
                        f'at +{elapsed:.3f}s: '
                        f'robot[{self._format_transform(observation.robot)}]; '
                        f'tracking[{self._format_transform(observation.tracking)}]'
                    )
                else:
                    self.node.get_logger().warning(
                        f'Sample {next_index} stability observation '
                        f'{observation_index + 1} had no valid TF'
                    )

                if observation_index + 1 < self.diagnostic_observation_count:
                    elapsed = wall_time.monotonic() - started
                    next_time = (observation_index + 1) * self.diagnostic_observation_interval
                    wall_time.sleep(max(0.0, next_time - elapsed))

            if not observations:
                self.node.get_logger().warning(f'Sample {next_index} was not recorded because TF lookup failed')
                return False

            robot_transforms = [item.robot for item in observations]
            tracking_transforms = [item.tracking for item in observations]
            selected_index, inlier_count = self._select_marker_medoid(observations)
            selected_sample = observations[selected_index]
            outlier_indices = [
                index + 1 for index, item in enumerate(observations)
                if (self._position_distance(selected_sample.tracking, item.tracking)
                    > self.diagnostic_translation_inlier_threshold
                    or self._rotation_distance_degrees(selected_sample.tracking, item.tracking)
                    > self.diagnostic_rotation_inlier_threshold_degrees)
            ]
            self.node.get_logger().info(
                f'Sample {next_index} stability summary over {len(observations)}/'
                f'{self.diagnostic_observation_count} observations '
                f'({wall_time.monotonic() - started:.3f}s): '
                f'robot max pairwise delta='
                f'{self._max_pairwise_position_delta(robot_transforms) * 1000:.2f} mm, '
                f'{self._max_pairwise_rotation_delta_degrees(robot_transforms):.2f} deg; '
                f'marker max pairwise delta='
                f'{self._max_pairwise_position_delta(tracking_transforms) * 1000:.2f} mm, '
                f'{self._max_pairwise_rotation_delta_degrees(tracking_transforms):.2f} deg; '
                f'marker inlier cluster={inlier_count}/{len(observations)} '
                f'(thresholds {self.diagnostic_translation_inlier_threshold * 1000:.1f} mm, '
                f'{self.diagnostic_rotation_inlier_threshold_degrees:.1f} deg); '
                f'using observation {selected_index + 1}/{len(observations)} '
                'and its paired robot transform.'
            )
            if outlier_indices:
                self.node.get_logger().warning(
                    f'Sample {next_index} marker outlier observations: '
                    f'{outlier_indices}; excluded from the selected calibration sample'
                )
            if inlier_count < self.diagnostic_minimum_inlier_count:
                self.node.get_logger().error(
                    f'Sample {next_index} was rejected: only {inlier_count}/'
                    f'{len(observations)} marker observations agree within '
                    f'{self.diagnostic_translation_inlier_threshold * 1000:.1f} mm and '
                    f'{self.diagnostic_rotation_inlier_threshold_degrees:.1f} degrees '
                    f'(minimum {self.diagnostic_minimum_inlier_count}). '
                    'The marker pose is ambiguous or unstable; keep the robot still '
                    'and make the marker appear less front-on before retrying.'
                )
                return False
            if inlier_count < len(observations) // 2 + 1:
                self.node.get_logger().warning(
                    f'Sample {next_index} has no majority marker cluster; '
                    'the most-supported observation was selected, but review this pose'
                )
            sample = selected_sample

            self.node.get_logger().info(f'Sample {next_index} recorded; total samples={len(self.samples.samples) + 1}')
            new_samples = self.samples.samples
            new_samples.append(sample)
            self.samples.samples = new_samples
            return True
        except Exception as exc:
            self.node.get_logger().error(f'Could not take sample: {exc}')
            return False

    def remove_sample(self, index: int) -> int:
        """
        Removes a sample from the list. Returns the updated number of samples
        """
        if 0 <= index < len(self.samples.samples):
            new_samples = self.samples.samples
            del new_samples[index]
            self.samples.samples = new_samples
        return len(self.samples.samples)

    def get_samples(self) -> easy_handeye2_msgs.msg.SampleList:
        """
        Returns the samples accumulated so far.
        """
        return self.samples

    @staticmethod
    def _filepath_for_samplelist(name) -> pathlib.Path:
        return SAMPLES_DIRECTORY / f'{name}.samples'

    def load_samples(self) -> bool:
        filepath = HandeyeSampler._filepath_for_samplelist(self.handeye_parameters.name)
        with open(filepath) as f:
            m = yaml.safe_load(f.read())
            if not isinstance(m, dict):
                raise ValueError(f'Invalid sample list in {filepath}: expected a YAML mapping')
            ret = SampleList()
            set_message_fields(ret, m)
            self.samples = ret
        return True

    def save_samples(self) -> bool:
        if not os.path.exists(SAMPLES_DIRECTORY):
            os.makedirs(SAMPLES_DIRECTORY)
        filepath = HandeyeSampler._filepath_for_samplelist(self.handeye_parameters.name)
        with open(filepath, 'w') as f:
            f.write(message_to_yaml(self.samples))
        return True
