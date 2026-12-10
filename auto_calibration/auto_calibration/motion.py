"""MoveIt sampling and ROS service clients for automatic hand-eye calibration."""
import math
import random
import json
from datetime import datetime, timezone
import shutil
import sys
import time
from pathlib import Path

import rclpy
from easy_handeye2_msgs.srv import ComputeCalibration, SaveCalibration, TakeSample, RemoveSample
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import JointState
from rcl_interfaces.srv import GetParameters
import xml.etree.ElementTree as ET
from moveit_msgs.msg import MoveItErrorCodes
from moveit_msgs.srv import GetPositionIK, GetStateValidity
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

def wait_for_single_service(node, client, label, timeout_sec=5.0):
    """Wait out ROS discovery changes; check actual service endpoints, not node names."""
    deadline = time.monotonic() + timeout_sec
    while True:
        count = node.count_services(client.srv_name)
        if count == 1:
            return
        if not rclpy.ok() or time.monotonic() >= deadline:
            raise RuntimeError(f"{label}: service {client.srv_name} has {count} providers "
                               f"after {timeout_sec:.1f}s; expected 1. No request sent. "
                               "Check missing or duplicate calibration servers.")
        rclpy.spin_once(node, timeout_sec=0.1)


def quat_multiply(a, b):
    """Multiply ROS-order quaternions (x, y, z, w)."""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def rotate_vector_by_quaternion(vector, quaternion):
    """Rotate a tool-frame vector into the parent frame, using ROS xyzw order."""
    norm = math.sqrt(sum(component * component for component in quaternion))
    if not math.isfinite(norm) or norm < 1e-12:
        raise ValueError("Invalid initial TCP orientation")
    x, y, z, w = (component / norm for component in quaternion)
    rotated = quat_multiply(quat_multiply((x, y, z, w), (*vector, 0.0)), (-x, -y, -z, w))
    return rotated[:3]


def axis_angle_quaternion(axis, angle):
    half = angle / 2.0
    scale = math.sin(half)
    return (axis[0] * scale, axis[1] * scale, axis[2] * scale, math.cos(half))


class CalibrationReadiness(Node):
    """Monitor marker detection and wait for calibration services and TFs."""

    def __init__(self):
        super().__init__("auto_calibration_readiness")
        self.service_clients = {
            "take_sample": self.create_client(
                TakeSample, "/easy_handeye2/calibration/take_sample"
            ),
            "remove_sample": self.create_client(
                RemoveSample, "/easy_handeye2/calibration/remove_sample"
            ),
            "get_sample_list": self.create_client(
                TakeSample, "/easy_handeye2/calibration/get_sample_list"
            ),
            "compute_calibration": self.create_client(
                ComputeCalibration, "/easy_handeye2/calibration/compute_calibration"
            ),
            "save_calibration": self.create_client(
                SaveCalibration, "/easy_handeye2/calibration/save_calibration"
            ),
        }
        self.diagnostic_clients = {
            "compute_ik": self.create_client(GetPositionIK, "/compute_ik"),
            "check_state_validity": self.create_client(
                GetStateValidity, "/check_state_validity"
            ),
        }
        self.tf_buffer = Buffer()
        self.tf_node = Node("auto_calibration_readiness_tf_listener")
        self.tf_listener = TransformListener(self.tf_buffer, self.tf_node, spin_thread=True)

    def destroy_node(self):
        self.tf_listener.unregister()
        self.tf_listener.executor.shutdown()
        self.tf_listener.dedicated_listener_thread.join(timeout=3.0)
        self.tf_node.destroy_node()
        return super().destroy_node()

    def wait_for_marker(self, tracking_base, marker_frame, processes):
        """Wait indefinitely for the tracker to publish the requested marker TF."""
        last_report = 0.0
        while rclpy.ok():
            for label, process in processes:
                if process.poll() is not None:
                    raise RuntimeError(
                        f"{label} process exited early with code {process.returncode}"
                    )
            if self.tf_buffer.can_transform(tracking_base, marker_frame, Time()):
                print(
                    f"Detected marker: {tracking_base} -> {marker_frame}",
                    flush=True,
                )
                return

            now = time.monotonic()
            if now - last_report >= 5.0:
                print(
                    f"Marker not detected yet: {tracking_base} -> {marker_frame}. "
                    "Waiting. Check the camera image, marker ID, and camera view.",
                    flush=True,
                )
                last_report = now
            rclpy.spin_once(self, timeout_sec=0.1)

        raise RuntimeError("ROS 2 shut down while waiting for the ArUco marker")

    def wait_until_ready(self, base_frame, tool_link, tracking_base, marker_frame,
                         timeout_sec, processes, tracking_root=None):
        deadline = time.monotonic() + timeout_sec
        last_report = 0.0

        while rclpy.ok() and time.monotonic() < deadline:
            for label, process in processes:
                if process.poll() is not None:
                    raise RuntimeError(
                        f"{label} process exited early with code {process.returncode}"
                    )

            services_ready = all(
                client.wait_for_service(timeout_sec=0.0)
                for client in self.service_clients.values()
            )
            robot_tf_ready = self.tf_buffer.can_transform(base_frame, tool_link, Time())
            marker_tf_ready = self.tf_buffer.can_transform(
                tracking_base, marker_frame, Time()
            )
            camera_tf_ready = not tracking_root or self.tf_buffer.can_transform(tracking_root, tracking_base, Time())
            if services_ready and robot_tf_ready and marker_tf_ready and camera_tf_ready:
                self.get_logger().info(
                    "Calibration services, robot TF, and ArUco marker TF are ready."
                )
                return

            now = time.monotonic()
            if now - last_report >= 5.0:
                waiting = []
                if not services_ready:
                    waiting.append("Easy HandEye services")
                if not robot_tf_ready:
                    waiting.append(f"TF {base_frame} -> {tool_link}")
                if not camera_tf_ready:
                    waiting.append(f"camera TF {tracking_root} -> {tracking_base}")
                if not marker_tf_ready:
                    waiting.append(
                        f"marker TF {tracking_base} -> {marker_frame} (make the marker visible)"
                    )
                self.get_logger().info("Waiting for: " + "; ".join(waiting))
                last_report = now
            rclpy.spin_once(self, timeout_sec=0.1)

        raise TimeoutError(
            f"Calibration setup was not ready within {timeout_sec:.0f} seconds. "
            "Check the camera image, marker, Piper driver, and frame names."
        )

    def call_service(self, client, request, label, timeout_sec=None):
        wait_for_single_service(self, client, label)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_sec)
        if not future.done():
            raise TimeoutError(f"Timed out waiting for {label} service")
        if future.exception():
            raise RuntimeError(f"{label} service failed: {future.exception()}")
        return future.result()

    def clear_samples(self):
        """Remove server samples backwards, verify each response and final empty list."""
        response = self.call_service(self.service_clients["get_sample_list"],
                                     TakeSample.Request(), "read existing samples", timeout_sec=10.0)
        count = len(response.samples.samples)
        original = count
        print(f"Clearing previous samples: {count} samples currently stored.", flush=True)
        while count:
            request = RemoveSample.Request()
            request.sample_index = count-1
            response = self.call_service(self.service_clients["remove_sample"], request,
                                         "remove old sample", timeout_sec=10.0)
            new_count = len(response.samples.samples)
            if new_count != count-1:
                raise RuntimeError(f"Sample reset failed: expected {count-1} remaining samples, got {new_count}. Sampling will not start.")
            count = new_count
        final = self.call_service(self.service_clients["get_sample_list"],
                                  TakeSample.Request(), "verify empty sample list", timeout_sec=10.0)
        if final.samples.samples:
            raise RuntimeError("Samples reappeared after reset. Do not collect or load samples through the GUI concurrently. Sampling has not started.")
        print(f"Cleared {original} previous samples and verified an empty sample list. Starting preflight.", flush=True)

    def diagnose_goal(self, goal, tool_link, group_name):
        """Check whether a failed pose has an IK solution and a collision-free state."""
        ik_client = self.diagnostic_clients["compute_ik"]
        validity_client = self.diagnostic_clients["check_state_validity"]
        for service_name, client in (
            ("/compute_ik", ik_client),
            ("/check_state_validity", validity_client),
        ):
            if not client.wait_for_service(timeout_sec=2.0):
                self.get_logger().warning(
                    f"Planning diagnostic unavailable: {service_name} is not ready."
                )
                return {"status": "unavailable", "detail": f"{service_name} not ready"}

        ik_request = GetPositionIK.Request()
        ik_request.ik_request.group_name = group_name
        ik_request.ik_request.ik_link_name = tool_link
        ik_request.ik_request.pose_stamped = goal
        ik_request.ik_request.avoid_collisions = False
        ik_request.ik_request.timeout.sec = 2
        ik_result = self.call_service(
            ik_client, ik_request, "inverse kinematics diagnostic", timeout_sec=4.0
        )
        error_code = ik_result.error_code.val
        if error_code != MoveItErrorCodes.SUCCESS:
            if error_code == MoveItErrorCodes.NO_IK_SOLUTION:
                detail = "No IK solution was found; the target may be unreachable."
            else:
                detail = f"IK returned MoveIt error code {error_code}."
            self.get_logger().error("Planning diagnosis: " + detail)
            return {"status": "no_ik" if error_code == MoveItErrorCodes.NO_IK_SOLUTION else "ik_error", "error_code": error_code, "detail": detail}

        validity_request = GetStateValidity.Request()
        validity_request.robot_state = ik_result.solution
        validity_request.group_name = group_name
        validity_result = self.call_service(
            validity_client, validity_request, "collision diagnostic", timeout_sec=4.0
        )
        joint_state = ik_result.solution.joint_state
        solution = ", ".join(
            f"{name}={value:.3f}"
            for name, value in zip(joint_state.name, joint_state.position)
        )
        if validity_result.valid:
            self.get_logger().warning(
                "Planning diagnosis: IK found a collision-free goal state, but OMPL "
                "could not find a path from the current state. "
                f"IK joints: {solution}"
            )
            return {"status": "ik_valid_no_path", "joints": dict(zip(joint_state.name, joint_state.position))}

        contacts = [
            f"{contact.contact_body_1} vs {contact.contact_body_2}"
            for contact in validity_result.contacts[:5]
        ]
        contact_text = "; ".join(contacts) if contacts else "contact details unavailable"
        self.get_logger().error(
            "Planning diagnosis: IK found a goal state, but it is in collision or "
            f"invalid. Contacts: {contact_text}. IK joints: {solution}"
        )
        return {"status": "ik_invalid", "contacts": contacts, "joints": dict(zip(joint_state.name, joint_state.position))}


class AutomaticCalibration:
    """Move the Piper H and acquire, compute, and save calibration samples."""

    def __init__(self, base_frame="base_link", tool_link="tcp_link",
                 joint_state_topic="/feedback/joint_states", tcp_offset=None):
        self.node = Node("auto_calibration_motion")
        self.base_frame = base_frame
        self.tool_link = tool_link
        self.joint_state_topic = joint_state_topic
        self.rotation_delta_degrees = 35.0
        self.translation_delta_meters = 0.02
        self.settle_seconds = 1.5
        self.inter_pose_pause_seconds = 1.5
        self.max_planning_retries = 10
        self._joint_state_received = False
        self._joint_state_names = ()
        self.joint_state_node = Node("auto_calibration_joint_state_readiness")
        self._joint_state_subscription = self.joint_state_node.create_subscription(
            JointState, joint_state_topic, self._on_joint_state, 10
        )

        self.tf_buffer = Buffer()
        # The model-parameter client spins self.node separately. A TF listener
        # must own a different node so it is not removed from its executor.
        self.tf_node = Node("auto_calibration_tf_listener")
        self.tf_listener = TransformListener(self.tf_buffer, self.tf_node, spin_thread=True)
        from moveit_configs_utils import MoveItConfigsBuilder

        offset = tcp_offset if tcp_offset is not None else [0.0, 0.0, 0.10425, 0.0, 0.0, 0.0]
        urdf_mappings = {
            "arm_type": "piper_h", "effector_type": "agx_gripper", "revo2_type": "left",
            "tcp_offset_xyz": " ".join(str(v) for v in offset[:3]),
            "tcp_offset_rpy": " ".join(str(v) for v in offset[3:]),
        }
        srdf_mappings = {"arm_type": "piper_h", "effector_type": "agx_gripper", "revo2_type": "left"}
        moveit_config = (
            MoveItConfigsBuilder(robot_name="agx_arm", package_name="agx_arm_moveit")
            .robot_description(file_path="config/agx_arm.urdf.xacro", mappings=urdf_mappings)
            .robot_description_semantic(file_path="config/agx_arm.srdf.xacro", mappings=srdf_mappings)
            .robot_description_kinematics(file_path="config/kinematics.yaml")
            .joint_limits(file_path="config/joint_limits.yaml")
            .sensors_3d(file_path="config/sensors_3d.yaml")
            .trajectory_execution(file_path="config/moveit_controllers_gripper.yaml")
            .to_moveit_configs()
        )
        # Calibration does not require an independent point-cloud monitor; avoid
        # queuing camera data while its TF to the robot is still unknown.
        moveit_config.sensors_3d = {}
        moveit_parameters = moveit_config.to_dict()
        self.verify_running_moveit_model(moveit_parameters)
        moveit_parameters["planning_pipelines"] = {"pipeline_names": ["ompl"]}
        moveit_parameters.setdefault("ompl", {})["arm"] = {
            "planner_configs": ["RRTConnect"]
        }
        moveit_parameters["plan_request_params"] = {
            "planning_pipeline": "ompl",
            "planner_id": "RRTConnect",
            "planning_time": 1.0,
            "planning_attempts": 1,
            "max_velocity_scaling_factor": 0.2,
            "max_acceleration_scaling_factor": 0.2,
        }
        from moveit.planning import MoveItPy

        self.robot = MoveItPy(
            node_name="auto_calibration_moveit", config_dict=moveit_parameters,
            remappings={"joint_states": joint_state_topic}, provide_planning_service=False
        )
        self.planning = self.robot.get_planning_component("arm")

    def verify_running_moveit_model(self, expected):
        """Reject a different MoveIt robot, gripper or TCP before any planning."""
        service = "/move_group/get_parameters"
        client = self.node.create_client(GetParameters, service)
        try:
            if not client.wait_for_service(timeout_sec=8.0):
                raise RuntimeError("MoveIt /move_group is unavailable; start Piper H bringup first")
            if self.node.count_services(service) != 1:
                raise RuntimeError("Expected exactly one /move_group parameter service")
            request = GetParameters.Request()
            request.names = ["robot_description", "robot_description_semantic"]
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=8.0)
            if not future.done() or future.exception() is not None:
                raise RuntimeError("Cannot read running MoveIt robot model")
            values = future.result().values
            for key, value in zip(request.names, values):
                actual = value.string_value
                if not actual or ET.canonicalize(actual, strip_text=True) != ET.canonicalize(expected[key], strip_text=True):
                    raise RuntimeError(f"Running MoveIt {key} differs from calibration model. "
                                       "Check piper_h, agx_gripper and identical tcp_offset in bringup.")
            self.node.get_logger().info("Running MoveIt robot and TCP model match calibration configuration.")
        finally:
            self.node.destroy_client(client)

    def _on_joint_state(self, message):
        if (len(message.name) == len(message.position)
                and all(name in message.name for name in ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6"))):
            self._joint_state_received = True
            self._joint_state_names = tuple(message.name)

    def wait_for_joint_states(self, timeout_sec=10.0):
        """Do not start planning until the UR driver is publishing joint states."""
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not self._joint_state_received and time.monotonic() < deadline:
            rclpy.spin_once(self.joint_state_node, timeout_sec=0.1)
        if not self._joint_state_received:
            raise RuntimeError(
                f"No valid {self.joint_state_topic} message with six Piper joints received within "
                f"{timeout_sec:.0f} seconds. Confirm the configured robot or mock is publishing "
                f"{self.joint_state_topic} before starting calibration. "
                "No motion or sampling has started."
            )
        self.node.get_logger().info(
            "Received robot joint states: " + ", ".join(self._joint_state_names)
        )
        self.joint_state_node.destroy_node()

    def current_pose(self):
        transform = self.tf_buffer.lookup_transform(
            self.base_frame,
            self.tool_link,
            Time(),
            timeout=Duration(seconds=5.0),
        ).transform
        return (
            (transform.translation.x, transform.translation.y, transform.translation.z),
            (transform.rotation.x, transform.rotation.y,
             transform.rotation.z, transform.rotation.w),
        )

    def make_targets(self, position, orientation):
        """Sample single- and two-axis rotations plus base translations."""
        single = 20.0
        yaw = 20.0
        mixed = 15.0
        rotation_offsets = (
            (single, 0.0, 0.0), (-single, 0.0, 0.0),  # tool-X tilt ±20°
            (0.0, single, 0.0), (0.0, -single, 0.0),
            (0.0, 0.0, yaw), (0.0, 0.0, -yaw),
            (mixed, mixed, 0.0), (-mixed, -mixed, 0.0),
            (0.0, mixed, mixed), (0.0, -mixed, -mixed),
            (mixed, 0.0, -mixed), (-mixed, 0.0, mixed),
        )
        axes = ((1, 0, 0), (0, 1, 0), (0, 0, 1))
        rotations = []
        for roll, pitch, yaw in rotation_offsets:
            target = orientation
            for axis, degrees in zip(axes, (roll, pitch, yaw)):
                if degrees:
                    target = quat_multiply(
                        target,
                        axis_angle_quaternion(axis, math.radians(degrees)),
                    )
            rotations.append(target)
        # Add three equal, widely separated tilt directions in the tool X/Y
        # plane. They move the marker plane normal farther from its starting
        # direction while keeping the added excitation balanced around it.
        normal_tilt = math.radians(30.0)
        tilt_axes = (
            (1.0, 0.0, 0.0),
            (-0.5, math.sqrt(3.0) / 2.0, 0.0),
            (-0.5, -math.sqrt(3.0) / 2.0, 0.0),
        )
        for axis in tilt_axes:
            rotations.append(
                quat_multiply(orientation, axis_angle_quaternion(axis, normal_tilt))
            )
        offset = self.translation_delta_meters
        front_back_offset = 0.05
        translations = (
            (position[0] + offset, position[1], position[2]),
            (position[0], position[1] + offset, position[2]),
            (position[0], position[1], position[2] + offset),
            (position[0] - front_back_offset, position[1], position[2]),
            (position[0] + front_back_offset, position[1], position[2]),
        )
        return [(position, q) for q in rotations] + [(p, orientation) for p in translations]

    def select_random_targets(self, position, orientation, seed, max_candidates=120, required=20):
        """Plan bounded candidate poses once each; no execution or sampling."""
        self.wait_for_joint_states()
        rng = random.Random(seed)
        report_dir = Path.home() / '.ros' / 'auto_calibration' / 'preflight'
        report_dir.mkdir(parents=True, exist_ok=True)
        path = report_dir / f'random_preflight_{time.time_ns()}.json'
        report = {"status": "in_progress", "seed": seed, "required": required,
                  "max_candidates": max_candidates, "attempts_per_candidate": 1,
                  "base_frame": self.base_frame, "tool_link": self.tool_link,
                  "start_position_m": list(position), "start_orientation_xyzw": list(orientation),
                  "candidates": [], "return_to_start": "not_checked"}
        def save():
            tmp = path.with_suffix('.tmp')
            tmp.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
            tmp.replace(path)
        print(f'Random preflight report: {path}', flush=True)
        save()
        previous = None
        selected = []
        try:
            for index in range(1, max_candidates + 1):
                # Bounded offsets around the initial pose, in base metres and tool radians.
                offsets = [rng.uniform(-0.025, 0.025) for _ in range(3)]
                angles = [rng.uniform(-30.0, 30.0) for _ in range(3)]
                target_pos = tuple(position[i] + offsets[i] for i in range(3))
                target_q = orientation
                for axis, degrees in zip(((1, 0, 0), (0, 1, 0), (0, 0, 1)), angles):
                    target_q = quat_multiply(target_q, axis_angle_quaternion(axis, math.radians(degrees)))
                goal = PoseStamped()
                goal.header.frame_id = self.base_frame
                goal.header.stamp = self.node.get_clock().now().to_msg()
                goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = target_pos
                (goal.pose.orientation.x, goal.pose.orientation.y,
                 goal.pose.orientation.z, goal.pose.orientation.w) = target_q
                item = {"candidate": index, "position_m": list(target_pos),
                        "orientation_xyzw": list(target_q), "translation_m": offsets,
                        "tool_rotation_rpy_deg": angles, "status": "in_progress"}
                report['candidates'].append(item)
                save()
                if previous is None:
                    self.planning.set_start_state_to_current_state()
                else:
                    self.planning.set_start_state(robot_state=previous)
                self.planning.set_goal_state(pose_stamped_msg=goal, pose_link=self.tool_link)
                plan = self.planning.plan()
                if plan and len(plan.trajectory):
                    selected.append((target_pos, target_q))
                    previous = plan.trajectory[len(plan.trajectory)-1]
                    item['status'] = 'selected'
                    item['sample_index'] = len(selected)
                else:
                    item['status'] = 'unplannable'
                save()
                print(f'Random candidate {index}/{max_candidates}: {item["status"]}; {len(selected)}/{required} selected', flush=True)
                if len(selected) >= required:
                    break
            if len(selected) == required:
                home = PoseStamped()
                home.header.frame_id = self.base_frame
                home.header.stamp = self.node.get_clock().now().to_msg()
                home.pose.position.x, home.pose.position.y, home.pose.position.z = position
                (home.pose.orientation.x, home.pose.orientation.y,
                 home.pose.orientation.z, home.pose.orientation.w) = orientation
                self.planning.set_start_state(robot_state=previous)
                self.planning.set_goal_state(pose_stamped_msg=home, pose_link=self.tool_link)
                plan = self.planning.plan()
                report['return_to_start'] = 'passed' if plan and len(plan.trajectory) else 'failed'
            report['status'] = 'completed'
            save()
        finally:
            if report['status'] != 'completed':
                report['status'] = 'interrupted_or_error'
                save()
            self.planning.set_start_state_to_current_state()
        print(f'Random preflight selected {len(selected)}/{required}; return={report["return_to_start"]}; report={path}', flush=True)
        return selected, report['return_to_start'] == 'passed'

    def marker_is_fresh(self, readiness, max_age_seconds=0.5):
        rclpy.spin_once(readiness, timeout_sec=0.1)
        try:
            marker = readiness.tf_buffer.lookup_transform(self.tracking_base, self.marker_frame, Time())
            stamp_ns = marker.header.stamp.sec * 1_000_000_000 + marker.header.stamp.nanosec
            age = (readiness.get_clock().now().nanoseconds - stamp_ns) / 1e9
            if not 0.0 <= age <= max_age_seconds:
                print(f"Marker TF age {age:.3f}s exceeds allowed range 0..{max_age_seconds}s", flush=True)
                return False
            return True
        except TransformException as exc:
            print(f"Marker TF unavailable: {exc}", flush=True)
            return False

    def compare_rotation_starts(self, position, orientation, readiness):
        """Compare live and sequential start states without executing motion."""
        self.wait_for_joint_states()
        report_dir = Path.home() / '.ros' / 'auto_calibration' / 'preflight'
        report_dir.mkdir(parents=True, exist_ok=True)
        path = report_dir / f'compare_rotations_{time.time_ns()}.json'
        report = {"created_utc": datetime.now(timezone.utc).isoformat(),
                  "status": "in_progress", "test": "compare_rotations",
                  "note": "Live state is sampled again for each plan; keep the robot still. "
                          "Sequential state is the previous successful sequential plan endpoint. "
                          "Diagnostics use the IK service seed and do not prove infeasibility.",
                  "base_frame": self.base_frame, "tool_link": self.tool_link,
                  "joint_state_topic": self.joint_state_topic,
                  "start_position_m": list(position), "start_orientation_xyzw": list(orientation),
                  "max_attempts": self.max_planning_retries, "poses": []}
        def save():
            tmp = path.with_suffix('.tmp')
            tmp.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
            tmp.replace(path)
        save()
        print(f'Comparison report: {path}', flush=True)
        previous = None
        try:
            for axis_name, axis in (("x", (1, 0, 0)), ("y", (0, 1, 0))):
                for degrees in (10, -10, 20, -20, 35, -35):
                    q = quat_multiply(orientation, axis_angle_quaternion(axis, math.radians(degrees)))
                    goal = PoseStamped()
                    goal.header.frame_id = self.base_frame
                    goal.header.stamp = self.node.get_clock().now().to_msg()
                    goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = position
                    (goal.pose.orientation.x, goal.pose.orientation.y,
                     goal.pose.orientation.z, goal.pose.orientation.w) = q
                    item = {"axis": axis_name, "degrees": degrees,
                            "position_m": list(position), "orientation_xyzw": list(q),
                            "live": {"status": "not_started"},
                            "sequential": {"status": "not_started"}, "diagnosis": None}
                    report['poses'].append(item)
                    save()
                    for mode in ('live', 'sequential'):
                        entry = item[mode]
                        entry.update(status='in_progress', attempts=0,
                                     start='current_feedback' if mode == 'live' or previous is None
                                     else 'previous_successful_sequential_goal')
                        save()
                        plan = None
                        for attempt in range(1, self.max_planning_retries + 1):
                            entry['attempts'] = attempt
                            save()
                            if mode == 'live' or previous is None:
                                self.planning.set_start_state_to_current_state()
                            else:
                                self.planning.set_start_state(robot_state=previous)
                            self.planning.set_goal_state(pose_stamped_msg=goal, pose_link=self.tool_link)
                            print(f'Compare {axis_name} {degrees:+} deg, {mode}, attempt {attempt}/{self.max_planning_retries}', flush=True)
                            plan = self.planning.plan()
                            if plan and len(plan.trajectory):
                                break
                        entry['status'] = 'passed' if plan and len(plan.trajectory) else 'failed'
                        if mode == 'sequential' and entry['status'] == 'passed':
                            previous = plan.trajectory[len(plan.trajectory) - 1]
                        save()
                    if item['live']['status'] == 'failed' or item['sequential']['status'] == 'failed':
                        try:
                            item['diagnosis'] = readiness.diagnose_goal(goal, self.tool_link, 'arm')
                        except Exception as exc:
                            item['diagnosis'] = {"status": "error", "detail": str(exc)}
                        save()
                    print(f"Result {axis_name} {degrees:+} deg: live={item['live']['status']}, sequential={item['sequential']['status']}", flush=True)
            report['status'] = 'completed'
            save()
        finally:
            if report['status'] != 'completed':
                report['status'] = 'interrupted_or_error'
                save()
            self.planning.set_start_state_to_current_state()
        print(f'Comparison complete; report: {path}', flush=True)
        return report

    def preflight_targets(self, targets, start_position, start_orientation, readiness):
        """Preflight each sample pose; mark unplannable poses to skip."""
        self.wait_for_joint_states()
        self.planning.set_start_state_to_current_state()
        previous = None
        print(f"Starting preflight for {len(targets)} sample poses and the return to the starting pose. No motion or sampling at this stage.", flush=True)
        feasible_indices = set()
        report_dir = Path.home() / '.ros' / 'auto_calibration' / 'preflight'
        report_dir.mkdir(parents=True, exist_ok=True)
        report_path = report_dir / f"preflight_{time.time_ns()}.json"
        report = {"created_utc": datetime.now(timezone.utc).isoformat(),
                  "status": "in_progress", "base_frame": self.base_frame,
                  "tool_link": self.tool_link, "joint_state_topic": self.joint_state_topic,
                  "start_position_m": list(start_position),
                  "start_orientation_xyzw": list(start_orientation),
                  "max_attempts": self.max_planning_retries, "poses": [],
                  "return_to_start": "not_checked"}
        def save_report():
            tmp = report_path.with_suffix('.tmp')
            tmp.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n")
            tmp.replace(report_path)
        save_report()
        print(f"Preflight report: {report_path}", flush=True)
        try:
            for index, (position, orientation) in enumerate(targets, start=1):
                label = f"sample pose {index}/{len(targets)}"
                goal = PoseStamped()
                goal.header.frame_id = self.base_frame
                goal.header.stamp = self.node.get_clock().now().to_msg()
                goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = position
                (goal.pose.orientation.x, goal.pose.orientation.y,
                 goal.pose.orientation.z, goal.pose.orientation.w) = orientation
                print(f"Preflight {label}: XYZ={position}, quaternion={orientation}", flush=True)
                pose_info = {"index": index,
                             "category": "tool_rotation" if index <= 15 else "base_translation",
                             "position_m": list(position), "orientation_xyzw": list(orientation),
                             "status": "in_progress", "attempts": 0, "diagnosis": None}
                rotations = [(35, 0, 0), (-35, 0, 0), (0, 35, 0), (0, -35, 0),
                             (0, 0, 40), (0, 0, -40), (25, 25, 0), (-25, -25, 0),
                             (0, 25, 25), (0, -25, -25), (25, 0, -25), (-25, 0, 25)]
                if index <= 12:
                    pose_info["tool_rotation_rpy_degrees"] = rotations[index - 1]
                elif index <= 15:
                    axes = [(1, 0, 0), (-0.5, math.sqrt(3) / 2, 0),
                            (-0.5, -math.sqrt(3) / 2, 0)]
                    pose_info["tool_tilt_axis"] = axes[index - 13]
                    pose_info["tool_tilt_degrees"] = 50
                else:
                    pose_info["base_translation_m"] = [position[i] - start_position[i] for i in range(3)]
                report["poses"].append(pose_info)
                save_report()
                plan = None
                for attempt in range(1, self.max_planning_retries + 1):
                    pose_info["attempts"] = attempt
                    save_report()
                    if previous is None:
                        self.planning.set_start_state_to_current_state()
                    else:
                        self.planning.set_start_state(robot_state=previous)
                    self.planning.set_goal_state(pose_stamped_msg=goal, pose_link=self.tool_link)
                    print(f"Preflight {label}: planning attempt {attempt}/{self.max_planning_retries}...", flush=True)
                    plan = self.planning.plan()
                    if plan and len(plan.trajectory):
                        break
                if not plan or not len(plan.trajectory):
                    try:
                        pose_info["diagnosis"] = readiness.diagnose_goal(goal, self.tool_link, "arm")
                    except Exception as exc:
                        pose_info["diagnosis"] = {"status": "error", "detail": str(exc)}
                        self.node.get_logger().warning(
                            f"Preflight diagnostics for {label} failed: {exc}"
                        )
                    pose_info["status"] = "failed"
                    save_report()
                    print(f"Preflight could not plan {label}; it will be skipped.", flush=True)
                    continue
                previous = plan.trajectory[len(plan.trajectory)-1]
                feasible_indices.add(index)
                pose_info["status"] = "passed"
                save_report()
                print(f"Preflight passed: {label}", flush=True)

            # Returning home is useful but does not invalidate otherwise usable
            # calibration samples if MoveIt cannot plan that final segment.
            home = PoseStamped()
            home.header.frame_id = self.base_frame
            home.header.stamp = self.node.get_clock().now().to_msg()
            home.pose.position.x, home.pose.position.y, home.pose.position.z = start_position
            (home.pose.orientation.x, home.pose.orientation.y,
             home.pose.orientation.z, home.pose.orientation.w) = start_orientation
            self.planning.set_start_state_to_current_state() if previous is None else \
                self.planning.set_start_state(robot_state=previous)
            self.planning.set_goal_state(pose_stamped_msg=home, pose_link=self.tool_link)
            home_plan = self.planning.plan()
            return_feasible = bool(home_plan and len(home_plan.trajectory))
            report["return_to_start"] = "passed" if return_feasible else "failed"
            report["status"] = "completed"
            save_report()
            if return_feasible:
                print("Preflight passed: return to the starting pose.", flush=True)
            else:
                print("Preflight could not plan the return to the starting pose; the workflow will still attempt it after sampling.", flush=True)
        finally:
            if report["status"] != "completed":
                report["status"] = "interrupted_or_error"
                save_report()
            self.planning.set_start_state_to_current_state()
        print(f"Preflight complete: {len(feasible_indices)}/{len(targets)} sample poses are plannable.", flush=True)
        return feasible_indices, return_feasible

    def plan_and_execute(self, position, orientation, label, readiness, diagnose=True):
        goal = PoseStamped()
        goal.header.frame_id = self.base_frame
        goal.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.position.x, goal.pose.position.y, goal.pose.position.z = position
        (goal.pose.orientation.x, goal.pose.orientation.y,
         goal.pose.orientation.z, goal.pose.orientation.w) = orientation
        start_position, start_orientation = self.current_pose()
        self.node.get_logger().info(
            f"Pose diagnostic for target {label}: "
            f"start position={tuple(round(v, 4) for v in start_position)}, "
            f"start quaternion={tuple(round(v, 4) for v in start_orientation)}; "
            f"goal position={tuple(round(v, 4) for v in position)}, "
            f"goal quaternion={tuple(round(v, 4) for v in orientation)}"
        )
        result = None
        for attempt in range(1, self.max_planning_retries + 1):
            self.planning.set_start_state_to_current_state()
            self.planning.set_goal_state(
                pose_stamped_msg=goal, pose_link=self.tool_link
            )
            result = self.planning.plan()
            if result:
                break
            self.node.get_logger().warning(
                f"Planning target {label} failed (attempt {attempt}/"
                f"{self.max_planning_retries}); retrying."
            )
            if attempt < self.max_planning_retries:
                time.sleep(0.25)
        if not result:
            if diagnose:
                try:
                    readiness.diagnose_goal(goal, self.tool_link, "arm")
                except Exception as exc:
                    self.node.get_logger().error(
                        f"Planning diagnostics could not complete: {exc}"
                    )
            print(
                f"MoveIt could not plan target {label} after "
                f"{self.max_planning_retries} attempts. Skipping this pose.",
                flush=True,
            )
            return False
        status = self.robot.execute(result.trajectory, controllers=[])
        if not status:
            raise RuntimeError(f"Target {label} execution failed; no sample collected")
        return True

    @staticmethod
    def print_calibration(calibration):
        parameters = calibration.parameters
        translation = calibration.transform.translation
        rotation = calibration.transform.rotation
        if parameters.calibration_type == "eye_in_hand":
            parent, child = (
                parameters.robot_effector_frame, parameters.tracking_base_frame
            )
        else:
            parent, child = parameters.robot_base_frame, parameters.tracking_base_frame

        print("\n========== Easy HandEye 2 Calibration Result ==========")
        print(f"Calibration type: {parameters.calibration_type}")
        print(f"TF: {parent} -> {child}")
        print(
            "translation [m]: "
            f"x={translation.x:.9f}, y={translation.y:.9f}, z={translation.z:.9f}"
        )
        print(
            "rotation quaternion [x, y, z, w]: "
            f"[{rotation.x:.9f}, {rotation.y:.9f}, "
            f"{rotation.z:.9f}, {rotation.w:.9f}]"
        )
        x, y, z, w = rotation.x, rotation.y, rotation.z, rotation.w
        matrix = (
            (1 - 2 * (y*y + z*z), 2 * (x*y - z*w),
             2 * (x*z + y*w), translation.x),
            (2 * (x*y + z*w), 1 - 2 * (x*x + z*z),
             2 * (y*z - x*w), translation.y),
            (2 * (x*z - y*w), 2 * (y*z + x*w),
             1 - 2 * (x*x + y*y), translation.z),
            (0.0, 0.0, 0.0, 1.0),
        )
        print("matrix [R | t]:")
        for row in matrix:
            print("  [" + ", ".join(f"{value:.9f}" for value in row) + "]")
        print("==============================================\n")

    @staticmethod
    def structured_candidates():
        """Fixed local-axis targets around the initial pose, in increasing angles."""
        candidates = []
        axes = "XYZ"
        # First try each rotation without translating the tool.
        for magnitude in (10.0, 20.0, 30.0):
            for axis in range(3):
                for sign in (1, -1):
                    angles = [0.0, 0.0, 0.0]
                    angles[axis] = sign * magnitude
                    candidates.append((f"{axes[axis]}{'+' if sign > 0 else '-'}", tuple(angles), (0.0, 0.0, 0.0)))
        # If the corresponding in-place target could not be planned, try
        # initial TCP-frame translations. Across angles, cover positive and negative
        # X, Y, and Z directions while keeping the overall limit at 100.
        offsets_by_angle = {
            10.0: ((0.01, 0., 0.), (-0.01, 0., 0.), (0., 0.01, 0.), (0., -0.01, 0.)),
            20.0: ((0., 0., 0.02), (0., 0., -0.02), (0.02, 0., 0.), (-0.02, 0., 0.)),
            30.0: ((0., 0.02, 0.), (0., -0.02, 0.), (0., 0., 0.02), (0., 0., -0.02)),
        }
        for magnitude in (10.0, 20.0, 30.0):
            for offset in offsets_by_angle[magnitude]:
                for axis in range(3):
                    for sign in (1, -1):
                        angles = [0.0, 0.0, 0.0]
                        angles[axis] = sign * magnitude
                        candidates.append((f"{axes[axis]}{'+' if sign > 0 else '-'}", tuple(angles), offset))
        for first, second, first_sign, second_sign in (
            (0, 1, 1, 1), (0, 1, 1, -1), (0, 1, -1, 1), (0, 1, -1, -1),
            (1, 2, 1, 1), (1, 2, 1, -1), (1, 2, -1, 1), (1, 2, -1, -1),
            (2, 0, 1, 1), (2, 0, -1, -1),
        ):
            angles = [0.0, 0.0, 0.0]
            angles[first], angles[second] = 10.0 * first_sign, 10.0 * second_sign
            candidates.append(("mixed", tuple(angles), (0.0, 0.0, 0.0)))
        # Reserve 12 candidates for pure translations; try +/-2 cm, then
        # +/-4 cm if that direction has not produced a sample.
        translations = []
        for distance in (0.02, 0.04):
            for axis in range(3):
                for sign in (1, -1):
                    offset = [0.0, 0.0, 0.0]
                    offset[axis] = sign * distance
                    translations.append((f"T{axes[axis]}{'+' if sign > 0 else '-'}",
                                         (0.0, 0.0, 0.0), tuple(offset)))
        return candidates[:18] + translations + candidates[18:78] + candidates[90:]

    @staticmethod
    def report_sample_rotation_diversity(samples):
        """Summarize pairwise relative rotation axes from the recorded robot TFs."""
        import numpy as np
        import transforms3d.quaternions as tq
        rotations = []
        for sample in samples:
            q = sample.robot.rotation
            rotations.append(tq.quat2mat((q.w, q.x, q.y, q.z)))
        vectors = []
        for i in range(len(rotations)):
            for j in range(i + 1, len(rotations)):
                axis, angle = tq.quat2axangle(tq.mat2quat(rotations[i].T @ rotations[j]))
                vectors.append(np.asarray(axis) * angle)
        if not vectors:
            print("Rotation diversity: insufficient samples to assess.", flush=True)
            return
        vectors = np.asarray(vectors)
        energy = np.linalg.eigvalsh(vectors.T @ vectors)[::-1]
        if energy.sum() < 1e-12:
            print("Rotation diversity: no measurable rotation.", flush=True)
            return
        shares = energy / energy.sum() * 100
        print("Rotation diversity (principal-axis energy): "
              + ", ".join(f"{v:.1f}%" for v in shares), flush=True)
        if shares[-1] < 10:
            print("WARNING: rotations are weak in one direction; calibration may be poorly conditioned.", flush=True)

    def calibrate(self, readiness, random_seed):
        self.max_planning_retries = 1
        for key in ("take_sample", "get_sample_list", "remove_sample", "compute_calibration",
                    "save_calibration"):
            client = readiness.service_clients[key]
            while rclpy.ok() and not client.wait_for_service(timeout_sec=1.0):
                self.node.get_logger().info(f"Waiting for Easy HandEye 2 {key} service...")
            if not rclpy.ok():
                raise RuntimeError("ROS 2 shut down")

        sample_client = readiness.service_clients["take_sample"]
        readiness.clear_samples()

        start_position, start_orientation = self.current_pose()
        candidates = self.structured_candidates()
        max_candidates = len(candidates)
        captured_samples = []
        groups = ("X+", "X-", "Y+", "Y-", "Z+", "Z-", "mixed",
                  "TX+", "TX-", "TY+", "TY-", "TZ+", "TZ-")
        quotas = {group: (1 if group.startswith("T") else 2 if group == "mixed" else 3)
                  for group in groups}
        max_samples = sum(quotas.values())
        sampled_rotations = set()
        direction_counts = {group: 0 for group in groups}
        direction_attempts = {group: 0 for group in groups}
        print(f"Starting tool pose ({self.base_frame}): {start_position}", flush=True)
        print(f"Trying up to {max_candidates} structured candidates; single-axis signs "
              "are capped at 3 each, mixed-axis poses at 2, and each pure translation "
              "direction at 1. Each target is planned once.", flush=True)
        successful_poses = []
        skipped_poses = {}
        for index, (group, angles, offsets) in enumerate(candidates, start=1):
            if direction_counts[group] >= quotas[group] or (not group.startswith("T") and (group, angles) in sampled_rotations):
                continue
            direction_attempts[group] += 1
            base_offsets = rotate_vector_by_quaternion(offsets, start_orientation)
            position = tuple(start_position[i] + base_offsets[i] for i in range(3))
            orientation = start_orientation
            for axis, degrees in zip(((1, 0, 0), (0, 1, 0), (0, 0, 1)), angles):
                orientation = quat_multiply(orientation, axis_angle_quaternion(axis, math.radians(degrees)))
            print(f"\nPose {index}/{max_candidates} ({group}): rotation={angles} deg, "
                  f"initial TCP translation={offsets} m, base translation="
                  f"{tuple(round(v, 5) for v in base_offsets)} m; planning and moving...", flush=True)
            if not self.plan_and_execute(position, orientation, index, readiness, diagnose=False):
                skipped_poses[index] = "MoveIt planning failed"
                continue
            previous_sample_count = len(successful_poses)
            sample_count = previous_sample_count
            max_sample_attempts = 3
            for sample_attempt in range(1, max_sample_attempts + 1):
                time.sleep(self.settle_seconds if sample_attempt == 1 else 1.0)
                if not self.marker_is_fresh(readiness):
                    print(f"Pose {index}: marker TF missing or stale; sample not taken.", flush=True)
                    continue
                response = readiness.call_service(
                    sample_client, TakeSample.Request(), "take sample"
                )
                sample_count = len(response.samples.samples)
                if sample_count == previous_sample_count + 1:
                    break
                if sample_count != previous_sample_count:
                    raise RuntimeError(
                        f"Unexpected Easy HandEye sample count after pose {index}: "
                        f"expected {previous_sample_count} or {previous_sample_count + 1}, got {sample_count}"
                    )
                if sample_attempt < max_sample_attempts:
                    print(
                        f"Sample {index} was rejected as unstable; keeping the robot "
                        f"still and retrying ({sample_attempt + 1}/{max_sample_attempts}).",
                        flush=True,
                    )
            if sample_count != previous_sample_count + 1:
                skipped_poses[index] = "marker not detected or pose rejected as unstable"
                print(
                    f"Pose {index} was not sampled after {max_sample_attempts} attempts; "
                    "skipping it and continuing.", flush=True,
                )
                continue
            successful_poses.append(index)
            direction_counts[group] += 1
            sampled_rotations.add((group, angles))
            captured_samples = list(response.samples.samples)
            print(f"Captured sample for pose {index}: {len(successful_poses)}/{max_samples}", flush=True)
            if index < max_candidates:
                time.sleep(self.inter_pose_pause_seconds)

        print("\nReturning to the starting pose...", flush=True)
        returned_to_start = self.plan_and_execute(
            start_position, start_orientation, "return", readiness
        )
        if not returned_to_start:
            print("Could not plan the return to the starting pose.", flush=True)

        print("\n========== Sampling Summary ==========")
        print(f"Successful samples: {len(successful_poses)}/{max_samples} {successful_poses}")
        print(f"Candidates attempted: {sum(direction_attempts.values())}/{max_candidates}; skipped: {len(skipped_poses)}")
        for group in groups:
            print(f"  Direction {group}: {direction_counts[group]}/{quotas[group]} samples "
                  f"({direction_attempts[group]} planning attempts)")
        for pose_index, reason in sorted(skipped_poses.items()):
            print(f"  Pose {pose_index}: {reason}")
        print(f"Returned to starting pose: {'yes' if returned_to_start else 'no'}")
        self.report_sample_rotation_diversity(captured_samples)
        print("======================================\n", flush=True)

        if not returned_to_start:
            raise RuntimeError("Return to starting pose failed; calibration will not be saved.")
        print(f"Computing calibration with {len(successful_poses)} captured samples; "
              "the calibration backend must accept them and return a valid result.", flush=True)
        result = readiness.call_service(
            readiness.service_clients["compute_calibration"],
            ComputeCalibration.Request(), "compute calibration",
        )
        if not result.valid:
            raise RuntimeError("Easy HandEye 2 could not compute a valid calibration")
        transform = result.calibration.transform
        t, q = transform.translation, transform.rotation
        values = (t.x, t.y, t.z, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in values) or abs(sum(v*v for v in values[3:]) - 1.0) > 0.01:
            raise RuntimeError("Calibration returned an invalid transform; it will not be saved or published")
        self.print_calibration(result.calibration)
        from easy_handeye2.handeye_calibration import filepath_for_calibration
        previous = filepath_for_calibration(result.calibration.parameters.name)
        if previous.exists():
            backup = previous.with_name(previous.name + f".backup-{time.time_ns()}")
            shutil.copy2(previous, backup)
            print(f"Previous calibration backed up: {backup}", flush=True)
        save = readiness.call_service(
            readiness.service_clients["save_calibration"],
            SaveCalibration.Request(), "save calibration",
        )
        if not save.success:
            raise RuntimeError("Calibration computed, but Easy HandEye 2 could not save it")
        print(f"Calibration saved: {save.filepath.data}", flush=True)

    def shutdown(self):
        self.robot.shutdown()
        self.tf_listener.unregister()
        self.tf_listener.executor.shutdown()
        self.tf_listener.dedicated_listener_thread.join(timeout=3.0)
        self.tf_node.destroy_node()
        self.node.destroy_node()


def run_worker(args):
    """Execute one internal MoveItPy stage using this same script."""
    rclpy.init()
    readiness = None
    motion = None
    result_code = 0
    try:
        readiness = CalibrationReadiness()
        motion = AutomaticCalibration(args.robot_base_frame, args.robot_effector_frame,
                                      args.joint_state_topic, args.tcp_offset)
        motion.tracking_base = args.tracking_base_frame
        motion.marker_frame = args.tracking_marker_frame
        if args.preflight_only:
            motion.max_planning_retries = args.preflight_attempts
            motion.wait_for_joint_states()
            position, orientation = motion.current_pose()
            if args.random_preflight:
                selected, returned = motion.select_random_targets(position, orientation, args.random_seed, required=20)
                if len(selected) != 20 or not returned:
                    result_code = 1
            elif args.compare_rotations:
                motion.compare_rotation_starts(position, orientation, readiness)
            else:
                targets = motion.make_targets(position, orientation)[:args.preflight_limit]
                feasible, returned = motion.preflight_targets(targets, position, orientation, readiness)
                print(f"Preflight result: {len(feasible)}/{len(targets)} reachable; return={returned}", flush=True)
                if not feasible or not returned:
                    result_code = 1
        else:
            motion.calibrate(readiness, args.random_seed)
    except (KeyboardInterrupt, TransformException) as exc:
        print(f"Calibration interrupted: {exc}", file=sys.stderr, flush=True)
        result_code = 130
    except Exception as exc:
        print(f"Automatic calibration failed: {exc}", file=sys.stderr, flush=True)
        result_code = 1
    finally:
        if motion is not None:
            motion.shutdown()
        if readiness is not None:
            readiness.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return result_code


