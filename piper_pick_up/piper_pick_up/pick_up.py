#!/usr/bin/env python3
"""Capture a live camera cloud and execute a confirmed highest-score AnyGrasp task."""

import time
import math
import re
import threading
from types import SimpleNamespace
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Point, PoseStamped
from moveit.planning import MoveItPy
from moveit.core.robot_state import robotStateToRobotStateMsg
from moveit.core.robot_trajectory import RobotTrajectory
from moveit_msgs.srv import GetCartesianPath, GetPlanningScene
from moveit_msgs.msg import MoveItErrorCodes, PlanningSceneComponents, PlanningScene
from moveit_configs_utils import MoveItConfigsBuilder
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from sensor_msgs.msg import JointState, PointCloud2
from rcl_interfaces.srv import GetParameters
import xml.etree.ElementTree as ET
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from ament_index_python.packages import get_package_share_directory


DISPLAY_FRAME = "camera_color_optical_frame"


def optical_xyz(app, xyz, source_frame=None):
    """Convert displayed positions, independently of the planner/input frame."""
    source_frame = source_frame or app.base_frame
    if source_frame == DISPLAY_FRAME:
        return tuple(float(v) for v in xyz)
    tf = app.tf_buffer.lookup_transform(
        DISPLAY_FRAME, source_frame, Time(), timeout=Duration(seconds=3.0)
    ).transform
    rotated = rotate_vector(tf.rotation, xyz)
    return tuple(float(rotated[i] + getattr(tf.translation, axis))
                 for i, axis in enumerate("xyz"))


def rotate_vector(q, v):
    qv = (q.x, q.y, q.z)
    cross = (
        qv[1] * v[2] - qv[2] * v[1],
        qv[2] * v[0] - qv[0] * v[2],
        qv[0] * v[1] - qv[1] * v[0],
    )
    twice = tuple(2.0 * x for x in cross)
    second = (
        qv[1] * twice[2] - qv[2] * twice[1],
        qv[2] * twice[0] - qv[0] * twice[2],
        qv[0] * twice[1] - qv[1] * twice[0],
    )
    return tuple(v[i] + q.w * twice[i] + second[i] for i in range(3))


class PiperGripper:
    """Command the ROS controller and check the real gripper feedback separately."""
    def __init__(self):
        self.node = Node('piper_pick_up_gripper')
        self.client = ActionClient(self.node, FollowJointTrajectory, '/gripper_controller/follow_joint_trajectory')
        self.last = None
        self.received = 0.0
        self.node.create_subscription(JointState, '/feedback/joint_states', self.on_feedback, 10)

    def on_feedback(self, msg):
        if 'gripper' in msg.name:
            i = msg.name.index('gripper')
            if i < len(msg.position) and np.isfinite(msg.position[i]):
                self.last = msg.position[i]
                self.received = time.monotonic()

    def move_and_wait(self, position):
        if not self.client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('Gripper controller unavailable')
        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and (self.last is None or time.monotonic() - self.received > 0.5):
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if self.last is None or time.monotonic() - self.received > 0.5:
            raise RuntimeError('No fresh real gripper feedback; command not sent')
        initial_opening = self.last
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['gripper']
        point = JointTrajectoryPoint()
        point.positions = [float(position)]
        point.time_from_start.sec = 4
        goal.trajectory.points = [point]
        future = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        if not future.done() or future.exception() or not future.result().accepted:
            raise RuntimeError('Gripper command rejected or timed out')
        result = future.result().get_result_async()
        rclpy.spin_until_future_complete(self.node, result, timeout_sec=12.0)
        if not result.done() or result.exception() or result.result().result.error_code != 0:
            raise RuntimeError('Gripper controller failed or timed out')
        # The trajectory controller uses a simulated hardware interface. Its
        # success alone does not verify the physical gripper or grasp force.
        before = time.monotonic()
        while time.monotonic() - before < 1.0:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        if self.last is None or time.monotonic() - self.received > 0.5:
            raise RuntimeError('Physical gripper feedback missing after command')
        if position == 0.0 and initial_opening > 0.01 and self.last > initial_opening - 0.005:
            raise RuntimeError('Physical gripper did not visibly close; no arm return commanded')
        if position > 0 and abs(self.last - position) > 0.008:
            raise RuntimeError(f'Physical gripper did not reach open target: {self.last:.3f} m')
        print(f'Physical gripper opening: {self.last:.3f} m; grasp force is not verified.')

    def close(self):
        self.client.destroy()
        self.node.destroy_node()


class PickUp:
    def __init__(self):
        self.node = Node("piper_pick_up")
        from .live_input import validate_settings
        from .anygrasp_input import load_tool_config
        defaults = {
            "base_frame": "base_link", "tool_link": "tcp_link", "tcp_offset": 0.0,
            "planning_group": "arm", "robot_ip": "",
            "gripper_port": 63352, "gripper_backend": "ros",
            "max_velocity_scaling_factor": 0.1, "max_acceleration_scaling_factor": 0.1,
            "grasp_tool_config": str(Path(get_package_share_directory("piper_pick_up"))
                                     / "config/grasp_tool.example.json"),
            "pointcloud_topic": "/camera/camera/depth/color/points",
            "color_image_topic": "/camera/camera/color/image_raw",
            "color_camera_info_topic": "/camera/camera/color/camera_info",
            "cloud_timeout": 10.0, "cloud_max_age": 1.0,
            "voxel_size": 0.005, "max_points": 120000, "max_camera_depth": 2.0,
            "min_roi_points": 50,
            "docker_container": "anygrasp-fixed", "docker_use_sudo": True,
            "docker_sdk_dir": "/opt/anygrasp_sdk/grasp_detection",
            "checkpoint_path": "/opt/anygrasp_sdk/grasp_detection/log/checkpoint_detection.tar",
            "inference_timeout": 120.0, "gripper_height": 0.03,
            "exchange_dir": str(Path.home() / "anygrasp_docker/exchange"),
            "anygrasp_backend": "docker",
            "conda_python": "~/miniconda3/envs/anygrasp/bin/python",
            "conda_sdk_dir": "~/anygrasp_sdk/grasp_detection",
            "conda_checkpoint_path": "~/anygrasp_sdk/grasp_detection/log/checkpoint_detection.tar",
            "plan_only": False, "pregrasp_distance": 0.05,
            "require_pointcloud_obstacles": False,
            "require_virtual_table": True, "handover_vertical_offset": 0.10,
            "handover_min_radius": 0.15, "handover_max_radius": 0.40,
            "handover_min_z": 0.08, "handover_max_z": 0.45,
            "handover_stable_seconds": 0.6, "handover_stable_radius": 0.025,
            "handover_max_shift": 0.02, "handover_max_sample_age": 0.5,
            "handover_standoff": 0.10, "handover_ik_timeout": 0.1, "handover_max_plans": 4,
            "release_mode": "auto", "touch_distance": 0.06, "touch_points": 3,
            "touch_hold_seconds": 1.0, "hidden_hand_seconds": 1.5,
            "scene_obstacles": True, "obstacle_voxel": 0.02, "obstacle_padding": 0.01,
            "grasp_ik_timeout": 0.05, "grasp_max_plans": 8, "lift_distance": 0.08,
            "grasp_retries": 2, "grasp_min_width": 0.004, "retry_confirm": True,
            "ik_attempts": 12, "ik_seed_spread": 1.2, "object_clearance": 0.06,
            "table_height_correction": True, "table_z": float("nan"), "max_table_correction": 0.08,
            "grasp_shape": "auto",
        }
        for name, default in defaults.items():
            self.node.declare_parameter(name, default)
        self.settings = {name: self.node.get_parameter(name).value for name in defaults}
        validate_settings(self.settings)
        self.base_frame = self.settings["base_frame"]
        self.input_frame = DISPLAY_FRAME
        self.tool_link = self.settings["tool_link"]
        self.tcp_offset = float(self.settings["tcp_offset"])
        self.group = self.settings["planning_group"]
        self.robot_ip = self.settings["robot_ip"]
        self.gripper_port = self.settings["gripper_port"]
        self.gripper_backend = self.settings["gripper_backend"]
        self.velocity_scaling = self.settings["max_velocity_scaling_factor"]
        self.acceleration_scaling = self.settings["max_acceleration_scaling_factor"]
        self.tip_from_tool, self.max_opening = load_tool_config(
            self.settings["grasp_tool_config"], self.tool_link, self.tcp_offset)
        if self.max_opening > 0.1:
            raise ValueError("AnyGrasp max opening must be <= 0.1 m")
        self.gripper = None
        self.last_markers = None
        self.candidate_markers = []
        self.snapshot_base_from_camera = None
        self.start_state = None
        self.last_failure = ''
        self.obstacle_boxes = None
        self.failed_grasps = []

        urdf_mappings = {'arm_type': 'piper_h', 'effector_type': 'agx_gripper',
                         'revo2_type': 'left', 'tcp_offset_xyz': '0.0 0.0 0.10425',
                         'tcp_offset_rpy': '0.0 0.0 0.0'}
        srdf_mappings = {'arm_type': 'piper_h', 'effector_type': 'agx_gripper', 'revo2_type': 'left'}
        config = (MoveItConfigsBuilder(robot_name='agx_arm', package_name='agx_arm_moveit')
                  .robot_description(file_path='config/agx_arm.urdf.xacro', mappings=urdf_mappings)
                  .robot_description_semantic(file_path='config/agx_arm.srdf.xacro', mappings=srdf_mappings)
                  .robot_description_kinematics(file_path='config/kinematics.yaml')
                  .joint_limits(file_path='config/joint_limits.yaml')
                  .trajectory_execution(file_path='config/moveit_controllers_gripper.yaml')
                  .to_moveit_configs())
        config.sensors_3d = {}
        moveit_parameters = config.to_dict()
        self.verify_running_moveit_model(moveit_parameters)
        moveit_parameters["planning_pipelines"] = {"pipeline_names": ["ompl"]}
        ompl_parameters = moveit_parameters.setdefault("ompl", {})
        ompl_parameters[self.group] = {"planner_configs": ["RRTConnect"]}
        moveit_parameters["plan_request_params"] = {
            "planning_pipeline": "ompl",
            "planner_id": "RRTConnect",
            "planning_time": 5.0,
            "planning_attempts": 10,
            "max_velocity_scaling_factor": self.velocity_scaling,
            "max_acceleration_scaling_factor": self.acceleration_scaling,
        }
        self.robot = MoveItPy(
            node_name="piper_pick_up_moveit", config_dict=moveit_parameters,
            remappings={"joint_states": "/feedback/joint_states",
                        "planning_scene": "/monitored_planning_scene",
                        "monitored_planning_scene": "/piper_pick_up/monitored_planning_scene"},
            provide_planning_service=False
        )
        self.scene_monitor = self.robot.get_planning_scene_monitor()
        self.node.get_logger().info('MoveItPy monitors the move_group planning scene.')
        self.planning = self.robot.get_planning_component(self.group)
        self.cartesian_client = self.node.create_client(GetCartesianPath, "/compute_cartesian_path")
        self.node.get_logger().info(
            "Trajectory limits: velocity scaling="
            f"{self.velocity_scaling:.2f}, acceleration scaling={self.acceleration_scaling:.2f}."
        )
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node, spin_thread=True)
        self.latest_cloud_received = 0.0
        self.latest_octomap_scene_received = 0.0
        self.node.create_subscription(PlanningScene, '/monitored_planning_scene',
                                      self._on_obstacle_scene, 10)
        self.node.create_subscription(PointCloud2, self.settings['pointcloud_topic'],
                                      self._on_obstacle_cloud, qos_profile_sensor_data)
        marker_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.target_path_pub = self.node.create_publisher(
            MarkerArray, "~/target_and_path_markers", marker_qos)
        # Also feed the existing bringup RViz target/path display. Periodic
        # publication supports its volatile subscription and late subscribers.
        self.marker_timer = self.node.create_timer(1.0, self.refresh_markers)

    def _on_obstacle_cloud(self, msg):
        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        age = (self.node.get_clock().now().nanoseconds - stamp_ns) / 1e9
        if msg.header.frame_id and 0 <= age <= 2.0 and msg.width and msg.height:
            self.latest_cloud_received = time.monotonic()

    def _on_obstacle_scene(self, msg):
        if msg.world.octomap.octomap.data and msg.world.octomap.header.frame_id:
            self.latest_octomap_scene_received = time.monotonic()

    def verify_obstacles(self):
        require_cloud = self.settings['require_pointcloud_obstacles']
        require_table = self.settings['require_virtual_table']
        if not require_cloud and not require_table:
            raise RuntimeError('No obstacle source required; enable virtual table or point cloud checks')
        if require_cloud and time.monotonic() - self.latest_cloud_received > 3.0:
            raise RuntimeError('No recent camera point cloud; cannot verify obstacle map')
        if require_cloud and time.monotonic() - self.latest_octomap_scene_received > 5.0:
            raise RuntimeError('No recent planning scene with Octomap; cannot verify obstacle map')
        # MoveItPy plans locally; it must receive the same kind of map as the
        # move_group Cartesian-path service. Check both independently.
        checker = Node('piper_pick_up_scene_check')
        client = checker.create_client(GetPlanningScene, '/get_planning_scene')
        try:
            if not client.wait_for_service(timeout_sec=3.0):
                raise RuntimeError('MoveIt planning-scene service unavailable')
            request = GetPlanningScene.Request()
            request.components.components = (PlanningSceneComponents.OCTOMAP |
                                             PlanningSceneComponents.WORLD_OBJECT_GEOMETRY)
            future = client.call_async(request)
            rclpy.spin_until_future_complete(checker, future, timeout_sec=4.0)
            if not future.done() or future.exception() or future.result() is None:
                raise RuntimeError('Could not read MoveIt obstacle map')
            remote_world = future.result().scene.world
            if require_table:
                with self.scene_monitor.read_write() as scene:
                    for obj in remote_world.collision_objects:
                        if obj.id == 'ur3_virtual_table_collision':
                            scene.apply_collision_object(obj)
            with self.scene_monitor.read_only() as scene:
                local_world = scene.planning_scene_message.world
            if require_table:
                objects = []
                for name, world in (('move_group', remote_world), ('pickup planner', local_world)):
                    tables = [o for o in world.collision_objects if o.id == 'ur3_virtual_table_collision']
                    if len(tables) != 1 or not tables[0].primitives or not tables[0].primitive_poses:
                        raise RuntimeError(f'{name} lacks the virtual table collision object')
                    obj = tables[0]
                    primitive = obj.primitives[0]
                    if (obj.header.frame_id not in (self.base_frame, 'world') or primitive.type != primitive.BOX
                            or len(primitive.dimensions) != 3):
                        raise RuntimeError(f'{name} has an invalid virtual table')
                    values = list(primitive.dimensions) + [obj.pose.position.z + obj.primitive_poses[0].position.z]
                    if not all(math.isfinite(v) for v in values):
                        raise RuntimeError(f'{name} has non-finite virtual table geometry')
                    objects.append(values)
                if not np.allclose(objects[0], objects[1], atol=1e-6):
                    raise RuntimeError('Virtual table differs between move_group and pickup planner')
                self.virtual_table_top = float(objects[0][3] + 0.5 * objects[0][2])
            if require_cloud:
                for name, world in (('move_group', remote_world), ('pickup planner', local_world)):
                    if not world.octomap.octomap.data or not world.octomap.header.frame_id:
                        raise RuntimeError(f'{name} has no Octomap; enable point cloud in bringup')
        finally:
            checker.destroy_node()

    def verify_running_moveit_model(self, expected):
        service = '/move_group/get_parameters'
        client = self.node.create_client(GetParameters, service)
        try:
            if not client.wait_for_service(timeout_sec=8.0) or self.node.count_services(service) != 1:
                raise RuntimeError('Expected one running Piper H move_group')
            request = GetParameters.Request()
            request.names = ['robot_description', 'robot_description_semantic']
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=8.0)
            if not future.done() or future.exception() or future.result() is None:
                raise RuntimeError('Cannot read running MoveIt robot model')
            values = future.result().values
            if len(values) != len(request.names):
                raise RuntimeError('Incomplete running MoveIt robot model')
            for key, value in zip(request.names, values):
                if not value.string_value or ET.canonicalize(value.string_value, strip_text=True) != ET.canonicalize(expected[key], strip_text=True):
                    raise RuntimeError(f'Running MoveIt {key} differs from Piper H pickup model')
        finally:
            self.node.destroy_client(client)

    def refresh_markers(self):
        if self.last_markers is not None:
            self.target_path_pub.publish(self.last_markers)

    def verify_snapshot(self):
        from .anygrasp_input import matrix_from_transform
        from .live_input import verify_fixed_camera
        latest = self.tf_buffer.lookup_transform(
            self.base_frame, DISPLAY_FRAME, Time(), timeout=Duration(seconds=3.0))
        verify_fixed_camera(self.snapshot_base_from_camera, matrix_from_transform(latest.transform))

    # ------------------------------------------------------------------ obstacles from the camera
    OBSTACLE_ID = 'pickup_scene_obstacles'

    def robot_link_positions(self, state):
        """Link origins (base frame) at the given state: (chain along the arm, other links)."""
        base_inv = np.linalg.inv(np.asarray(state.get_global_link_transform(self.base_frame), dtype=float))

        def where(name):
            try:
                return (base_inv @ np.asarray(state.get_global_link_transform(name), dtype=float))[:3, 3]
            except Exception:                          # link not in this robot model
                return None
        chain = [p for p in (where(n) for n in ('base_link', 'link1', 'link2', 'link3', 'link4',
                                                 'link5', 'link6', self.tool_link)) if p is not None]
        extra = [p for p in (where(n) for n in ('link7', 'link8', 'gripper_base')) if p is not None]
        return chain, extra

    def _apply_world_object(self, obj):
        """Apply a collision object to move_group (Cartesian service) and to the local MoveItPy scene."""
        from moveit_msgs.srv import ApplyPlanningScene
        node = Node('piper_pick_up_scene_apply')
        client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
        try:
            if not client.wait_for_service(timeout_sec=3.0):
                raise RuntimeError('MoveIt /apply_planning_scene service unavailable')
            request = ApplyPlanningScene.Request()
            request.scene.is_diff = True
            request.scene.robot_state.is_diff = True
            request.scene.world.collision_objects = [obj]
            future = client.call_async(request)
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.0)
            if not future.done() or future.exception() or not future.result().success:
                raise RuntimeError('move_group did not accept the camera obstacles')
        finally:
            node.destroy_node()
        with self.scene_monitor.read_write() as scene:
            scene.apply_collision_object(obj)

    def set_scene_obstacles(self, boxes):
        """boxes: N x 6 (centre xyz, size xyz) in the base frame; empty or None removes them."""
        from moveit_msgs.msg import CollisionObject
        from shape_msgs.msg import SolidPrimitive
        from geometry_msgs.msg import Pose
        obj = CollisionObject()
        obj.id = self.OBSTACLE_ID
        obj.header.frame_id = self.base_frame
        obj.pose.orientation.w = 1.0
        if boxes is None or len(boxes) == 0:
            if self.obstacle_boxes is None:
                return
            obj.operation = CollisionObject.REMOVE
            self._apply_world_object(obj)
            self.obstacle_boxes = None
            return
        obj.operation = CollisionObject.ADD
        for b in np.asarray(boxes, dtype=float):
            primitive = SolidPrimitive()
            primitive.type = SolidPrimitive.BOX
            primitive.dimensions = [float(v) for v in b[3:6]]
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = (float(v) for v in b[:3])
            pose.orientation.w = 1.0
            obj.primitives.append(primitive)
            obj.primitive_poses.append(pose)
        self._apply_world_object(obj)
        self.obstacle_boxes = np.asarray(boxes, dtype=float)

    def add_camera_obstacles(self, details):
        """Turn the captured scene (minus table, target object and robot) into MoveIt obstacles."""
        from .scene_obstacles import drop_boxes_in_zone, obstacle_points, table_patch, voxel_boxes
        if not self.settings['scene_obstacles']:
            print('scene_obstacles=false: planning with the virtual table only.', flush=True)
            return
        chain, extra = self.robot_link_positions(self.start_state)
        clearance = float(self.settings['object_clearance'])
        points = obstacle_points(details['base_points'], details['plane'], details['object'], chain, extra,
                                 selected=details.get('selected'), clearance=clearance)
        boxes, voxel = voxel_boxes(points, voxel=float(self.settings['obstacle_voxel']),
                                   pad=float(self.settings['obstacle_padding']))
        boxes = drop_boxes_in_zone(boxes, details['object'], clearance)
        boxes = np.vstack([boxes, table_patch(details['object'], details['plane'])[None, :]])
        self.set_scene_obstacles(boxes)
        if self.state_colliding(self.start_state):
            # Something was wrongly kept (e.g. a cable at the robot): never block the robot at start.
            self.set_scene_obstacles(None)
            print('WARNING: camera obstacles touch the robot at its start position; they were removed. '
                  'Planning with the virtual table only.', flush=True)
            return
        print(f'Obstacle avoidance: {len(points)} camera points -> {len(boxes) - 1} obstacle boxes '
              f'(voxel {voxel * 100:.1f} cm, +{self.settings["obstacle_padding"] * 100:.0f} cm safety gap) '
              f'plus a table box under the object. The target object and {clearance * 100:.0f} cm around it are left free.', flush=True)

    def clear_obstacles_near(self, point, radius=0.25):
        """Remove obstacle boxes near a point (e.g. the person's hand at handover)."""
        if self.obstacle_boxes is None:
            return
        keep = np.linalg.norm(self.obstacle_boxes[:, :3] - np.asarray(point)[None, :], axis=1) > radius
        if not keep.all():
            self.set_scene_obstacles(self.obstacle_boxes[keep])

    # ------------------------------------------------------------------ planning helpers
    def state_colliding(self, state, verbose=False):
        """True if the state hits the robot itself, the table or an obstacle."""
        try:
            with self.scene_monitor.read_only() as scene:
                return bool(scene.is_state_colliding(state, self.group, bool(verbose)))
        except (TypeError, AttributeError, RuntimeError) as exc:
            if not getattr(self, '_collision_check_warned', False):
                print(f'Collision pre-check unavailable ({exc}); relying on the planner.', flush=True)
                self._collision_check_warned = True
            return False

    def ik_state(self, seed, xyz, orientation):
        from moveit.core.robot_state import RobotState
        from geometry_msgs.msg import Pose
        goal = Pose()
        goal.position.x, goal.position.y, goal.position.z = map(float, xyz)
        goal.orientation = orientation
        state = RobotState(self.robot.get_robot_model())
        state.joint_positions = seed.joint_positions
        state.update()
        if not state.set_from_ik(self.group, goal, self.tool_link, float(self.settings['grasp_ik_timeout'])):
            return None
        state.update()
        return state

    def arm_joint_names(self, state):
        """Names of the planning group's joints (falls back to joint1..joint6)."""
        if getattr(self, '_arm_joints', None) is None:
            names = []
            try:
                group = self.robot.get_robot_model().get_joint_model_group(self.group)
                names = list(group.active_joint_model_names)
            except Exception:
                names = []
            if not names:
                names = [n for n in state.joint_positions if re.fullmatch(r'joint[1-6]', n)]
            self._arm_joints = names
        return self._arm_joints

    def free_ik(self, seed, xyz, orientation):
        """Collision-aware IK: (state, '') or (None, reason).

        The IK solver returns one arm configuration for a gripper pose; that one may hit the
        table, an obstacle or the robot itself while another configuration of the same gripper
        pose is free. So the seed is tried first, then ik_attempts nearby random seeds, and the
        collision-free solution closest to the seed is kept. reason is 'no IK' when no attempt
        found any solution, 'collision' when every solution collided.
        """
        rng = getattr(self, '_ik_rng', None)
        if rng is None:
            rng = self._ik_rng = np.random.default_rng(0)
        joints = self.arm_joint_names(seed)
        start = {n: float(seed.joint_positions[n]) for n in joints if n in seed.joint_positions}
        spread = float(self.settings['ik_seed_spread'])
        found_any = False
        colliding = None
        best, best_dist = None, None
        for attempt in range(1 + max(0, int(self.settings['ik_attempts']))):
            if attempt == 0:
                trial = seed
            else:
                from moveit.core.robot_state import RobotState
                trial = RobotState(self.robot.get_robot_model())
                positions = dict(seed.joint_positions)
                for n, v in start.items():
                    positions[n] = v + float(rng.uniform(-spread, spread))
                trial.joint_positions = positions
                trial.update()
            state = self.ik_state(trial, xyz, orientation)
            if state is None:
                continue
            found_any = True
            if self.state_colliding(state):
                colliding = state
                continue
            dist = sum(abs(float(state.joint_positions[n]) - v) for n, v in start.items())
            if best is None or dist < best_dist:
                best, best_dist = state, dist
            if attempt == 0 or best_dist < 0.5:
                break                                  # the seed's own answer, or one very close to it
        if best is not None:
            return best, ''
        if colliding is not None and not getattr(self, '_contacts_reported', False):
            self._contacts_reported = True
            print('Collision details for the first rejected grasp (MoveIt lists the touching parts '
                  'as "Found a contact between ..." in the log):', flush=True)
            self.state_colliding(colliding, verbose=True)
        return None, ('collision' if found_any else 'no IK')

    def tool_matrix(self, state):
        return (np.linalg.inv(np.asarray(state.get_global_link_transform(self.base_frame)))
                @ np.asarray(state.get_global_link_transform(self.tool_link)))

    def cartesian(self, start_state, xyz, orientation, min_fraction=0.999999):
        """Straight-line, collision-checked move of the TCP; (plan or None, fraction)."""
        if not self.cartesian_client.wait_for_service(timeout_sec=3.0):
            raise RuntimeError("MoveIt /compute_cartesian_path service is unavailable")
        from geometry_msgs.msg import Pose
        goal = Pose()
        goal.position.x, goal.position.y, goal.position.z = map(float, xyz)
        goal.orientation = orientation
        request = GetCartesianPath.Request()
        request.header.frame_id = self.base_frame
        request.start_state = robotStateToRobotStateMsg(start_state)
        request.group_name = self.group
        request.link_name = self.tool_link
        request.waypoints = [goal]
        request.max_step = 0.005
        request.jump_threshold = 1.5
        request.avoid_collisions = True
        request.max_velocity_scaling_factor = self.velocity_scaling
        request.max_acceleration_scaling_factor = self.acceleration_scaling
        future = self.cartesian_client.call_async(request)
        done = threading.Event()
        future.add_done_callback(lambda _: done.set())
        if not done.wait(15.0):
            future.cancel()
            raise RuntimeError("Cartesian path service timed out")
        response = future.result()
        fraction = float(getattr(response, 'fraction', 0.0) or 0.0)
        if response is None or response.error_code.val != MoveItErrorCodes.SUCCESS or fraction < min_fraction:
            return None, fraction
        trajectory = RobotTrajectory(self.robot.get_robot_model())
        trajectory.joint_model_group_name = self.group
        trajectory.set_robot_trajectory_msg(start_state, response.solution)
        if len(trajectory) < 2 or trajectory.duration <= 0:
            return None, fraction
        return SimpleNamespace(trajectory=trajectory), fraction

    def plan_pick_and_return(self, xyz, *, target_orientation, approach_axis):
        """Collision-free plan: start -> pregrasp -> straight approach -> (close) -> straight lift -> start.

        Cheap checks first (IK and collision of the grasp and pregrasp poses), so many candidate
        grasps can be tried quickly; the slow planner only runs for grasps that can work.
        Returns (outbound, approach, returning); returning has .lift (may be None) and .back.
        """
        self.verify_obstacles()
        self.last_failure = ''
        if self.start_state is None:
            return None, None, None
        grasp, why = self.free_ik(self.start_state, xyz, target_orientation)
        if grasp is None:
            self.last_failure = ('unreachable (no IK)' if why == 'no IK' else
                                 'every arm configuration hits the table or an obstacle at the grasp')
            return None, None, None
        pre_xyz = np.asarray(xyz) - self.settings["pregrasp_distance"] * np.asarray(approach_axis)
        pre, why = self.free_ik(grasp, pre_xyz, target_orientation)
        if pre is None:
            self.last_failure = ('pregrasp unreachable (no IK)' if why == 'no IK' else
                                 'every arm configuration hits an obstacle at the pregrasp')
            return None, None, None
        self.last_failure = 'planned'          # from here on the slow planner runs
        self.planning.set_start_state(robot_state=self.start_state)
        self.planning.set_goal_state(robot_state=pre)
        pre_plan = self.planning.plan()
        if not pre_plan or len(pre_plan.trajectory) == 0:
            print("Pregrasp planning failed (no collision-free path).")
            return None, None, None
        pre_state = pre_plan.trajectory[len(pre_plan.trajectory) - 1]
        approach_plan, fraction = self.cartesian(pre_state, xyz, target_orientation)
        if approach_plan is None:
            print(f"Cartesian approach incomplete: {fraction:.1%}")
            return pre_plan, None, None
        grasp_state = approach_plan.trajectory[len(approach_plan.trajectory) - 1]
        # Lift straight up first, so the object is not dragged across the table or into neighbours.
        lift_plan = None
        lift = float(self.settings['lift_distance'])
        if lift > 0:
            up = np.asarray(xyz, dtype=float) + np.array([0.0, 0.0, lift])
            lift_plan, fraction = self.cartesian(grasp_state, up, target_orientation, min_fraction=0.5)
            if lift_plan is None:
                print(f'Straight lift possible only {fraction:.0%}; returning directly from the grasp.')
        back_from = (lift_plan.trajectory[len(lift_plan.trajectory) - 1] if lift_plan else grasp_state)
        self.planning.set_start_state(robot_state=back_from)
        self.planning.set_goal_state(robot_state=self.start_state)
        return_plan = self.planning.plan()
        if not return_plan or len(return_plan.trajectory) == 0:
            print("Return planning failed.")
            return pre_plan, approach_plan, None
        self.publish_target_and_paths(approach_plan, return_plan, pre_plan)
        print(f"Pregrasp offset: {self.settings['pregrasp_distance']:.3f} m; Cartesian approach complete"
              + (f"; straight lift {lift * 100:.0f} cm." if lift_plan else "."))
        return pre_plan, approach_plan, SimpleNamespace(lift=lift_plan, back=return_plan)

    def plan_hand_handover(self, hand):
        """Try several handover poses near the palm: IK check first, then a full plan."""
        from scipy.spatial.transform import Rotation
        from geometry_msgs.msg import Pose
        from moveit.core.robot_state import RobotState
        from .handover_targets import handover_candidates
        self.verify_snapshot()
        self.verify_obstacles()
        if hand.header.frame_id != self.base_frame:
            raise RuntimeError('Hand point is not in the robot base frame')
        offset = float(self.settings['handover_vertical_offset'])
        if not math.isfinite(offset) or offset < 0.05:
            raise ValueError('Handover offset must be at least 0.05 m')
        palm = np.array([hand.point.x, hand.point.y, hand.point.z], dtype=float)
        if not np.all(np.isfinite(palm)):
            raise ValueError('Invalid hand position')
        self.clear_obstacles_near(palm)      # the person may have been in view when the scene was captured
        self.planning.set_start_state_to_current_state()
        state = self.planning.get_start_state()
        if state is None:
            raise RuntimeError('Current robot state unavailable')
        matrix = (np.linalg.inv(np.asarray(state.get_global_link_transform(self.base_frame)))
                  @ np.asarray(state.get_global_link_transform(self.tool_link)))
        candidates = handover_candidates(palm, matrix[:3, 3], Rotation.from_matrix(matrix[:3, :3]),
                                         self.settings)
        print(f'Captured palm ({self.base_frame}, m): {tuple(round(float(v), 4) for v in palm)}; '
              f'{len(candidates)} handover candidates', flush=True)
        planned = 0
        for label, xyz, rot in candidates:
            q = rot.as_quat()
            goal = Pose()
            goal.position.x, goal.position.y, goal.position.z = map(float, xyz)
            goal.orientation.x, goal.orientation.y, goal.orientation.z, goal.orientation.w = map(float, q)
            target = RobotState(self.robot.get_robot_model())
            target.joint_positions = state.joint_positions
            target.update()
            if not target.set_from_ik(self.group, goal, self.tool_link,
                                      float(self.settings['handover_ik_timeout'])):
                print(f'  {label}: no IK solution', flush=True)
                continue
            target.update()
            self.planning.set_start_state(robot_state=state)
            self.planning.set_goal_state(robot_state=target)
            plan = self.planning.plan()
            planned += 1
            if plan and len(plan.trajectory) > 0:
                self.publish_target_and_paths(plan, None)
                print(f'Handover planned: {label}, TCP {tuple(round(float(v), 3) for v in xyz)} m',
                      flush=True)
                return plan
            print(f'  {label}: IK found but no collision-free path', flush=True)
            if planned >= int(self.settings['handover_max_plans']):
                break
        print('Handover planning failed; waiting for a new hand position.', flush=True)
        return None

    def trajectory_tcp_points(self, plan):
        points = []
        trajectory = plan.trajectory
        for index in range(len(trajectory)):
            state = trajectory[index]
            base_transform = np.asarray(
                state.get_global_link_transform(self.base_frame), dtype=float
            )
            tool_transform = np.asarray(
                state.get_global_link_transform(self.tool_link), dtype=float
            )
            base_to_tool = np.linalg.inv(base_transform) @ tool_transform
            position = base_to_tool[:3, 3].copy()
            position += base_to_tool[:3, :3] @ np.array([0.0, 0.0, self.tcp_offset])
            point = Point()
            point.x, point.y, point.z = map(float, position)
            points.append(point)
        return points

    def publish_candidate_preview(self, candidates, base_from_camera):
        """Display top-scoring final grasp points and GraspNet axes in RViz."""
        markers = []
        ordered = sorted(enumerate(candidates), key=lambda pair: pair[1].score, reverse=True)[:10]
        stamp = self.node.get_clock().now().to_msg()
        for rank, (index, candidate) in enumerate(ordered, 1):
            tip = candidate.translation + candidate.depth * candidate.rotation[:, 0]
            point = base_from_camera[:3, :3] @ tip + base_from_camera[:3, 3]
            rotation = base_from_camera[:3, :3] @ candidate.rotation
            feasible_width = candidate.width <= self.max_opening
            sphere = Marker()
            sphere.header.frame_id, sphere.header.stamp = self.base_frame, stamp
            sphere.ns, sphere.id = 'candidate_points', index
            sphere.type, sphere.action = Marker.SPHERE, Marker.ADD
            sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = map(float, point)
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.025
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = (
                (1.0, 1.0, 1.0, 1.0) if feasible_width else (0.5, 0.5, 0.5, 1.0))
            markers.append(sphere)
            label = Marker()
            label.header = sphere.header
            label.ns, label.id = 'candidate_labels', index
            label.type, label.action = Marker.TEXT_VIEW_FACING, Marker.ADD
            label.pose.position.x, label.pose.position.y = float(point[0]), float(point[1])
            label.pose.position.z = float(point[2] + 0.035)
            label.pose.orientation.w = 1.0
            label.scale.z = 0.032
            label.color.r = label.color.g = label.color.b = label.color.a = 1.0
            label.text = f'#{rank} id={index} s={candidate.score:.3f}' + ('' if feasible_width else ' WIDTH')
            markers.append(label)
            # Red +X is the direction of approach; green +Y is the jaw axis.
            # The third (blue) axis completes the grasp orientation.
            for axis, color in enumerate(((1., 0.1, 0.1), (0.1, 1., 0.1), (0.1, 0.4, 1.))):
                arrow = Marker()
                arrow.header = sphere.header
                arrow.ns, arrow.id = f'candidate_axis_{axis}', index
                arrow.type, arrow.action = Marker.ARROW, Marker.ADD
                arrow.pose.orientation.w = 1.0
                end = point + 0.075 * rotation[:, axis]
                arrow.points = [Point(x=float(point[0]), y=float(point[1]), z=float(point[2])),
                                Point(x=float(end[0]), y=float(end[1]), z=float(end[2]))]
                arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.004, 0.008, 0.010
                arrow.color.r, arrow.color.g, arrow.color.b = color
                arrow.color.a = 0.9
                markers.append(arrow)
            print(f'Preview #{rank}: candidate id={index}, score={candidate.score:.4f}, '
                  f'width={candidate.width:.4f} m' + ('' if feasible_width else ' (exceeds opening)'), flush=True)
        self.candidate_markers = markers
        clear = Marker()
        clear.action = Marker.DELETEALL
        self.last_markers = MarkerArray(markers=[clear] + markers)
        self.target_path_pub.publish(self.last_markers)
        print('RViz preview: white point = final grasp TCP; red = approach +X, '
              'green = jaw +Y, blue = +Z; gray point / WIDTH = opening exceeded.', flush=True)

    def publish_target_and_paths(self, target_plan, return_plan, pre_plan=None):
        # The final trajectory state supplies the orientation for both home
        # and grasp markers, avoiding stale candidate axes on a home target.
        from .anygrasp_input import quaternion_from_matrix
        from geometry_msgs.msg import Quaternion
        state = target_plan.trajectory[len(target_plan.trajectory) - 1]
        base_to_tool = (np.linalg.inv(np.asarray(state.get_global_link_transform(self.base_frame)))
                        @ np.asarray(state.get_global_link_transform(self.tool_link)))
        xyz = base_to_tool[:3, 3] + base_to_tool[:3, :3] @ [0.0, 0.0, self.tcp_offset]
        q = quaternion_from_matrix(base_to_tool)
        orientation = Quaternion(x=float(q[0]), y=float(q[1]), z=float(q[2]), w=float(q[3]))
        markers = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers.markers.insert(0, clear)
        markers.markers.extend(self.candidate_markers)

        stamp = self.node.get_clock().now().to_msg()
        target = Marker()
        target.header.frame_id = self.base_frame
        target.header.stamp = stamp
        target.ns = "tcp_target"
        target.id = 0
        target.type = Marker.SPHERE
        target.action = Marker.ADD
        target.pose.position.x, target.pose.position.y, target.pose.position.z = xyz
        target.pose.orientation.w = 1.0
        target.scale.x = target.scale.y = target.scale.z = 0.07
        target.color.r, target.color.g, target.color.b, target.color.a = (1.0, 0.15, 0.05, 1.0)
        markers.markers.append(target)

        label = Marker()
        label.header.frame_id = self.base_frame
        label.header.stamp = stamp
        label.ns = "tcp_target_label"
        label.id = 1
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.pose.position.x = xyz[0]
        label.pose.position.y = xyz[1]
        label.pose.position.z = xyz[2] + 0.08
        label.pose.orientation.w = 1.0
        label.scale.z = 0.04
        label.color.r = label.color.g = label.color.b = label.color.a = 1.0
        display = optical_xyz(self, xyz)
        label.text = f"TCP ({DISPLAY_FRAME}) ({display[0]:.3f}, {display[1]:.3f}, {display[2]:.3f}) m"
        markers.markers.append(label)

        for index, axis in enumerate(((0.08, 0., 0.), (0., 0.08, 0.), (0., 0., 0.08))):
            arrow = Marker()
            arrow.header = target.header
            arrow.ns = "tcp_axes"
            arrow.id = 10 + index
            arrow.type = Marker.ARROW
            arrow.action = Marker.ADD
            arrow.pose.orientation.w = 1.0
            direction = rotate_vector(orientation, axis)
            arrow.points = [Point(x=float(xyz[0]), y=float(xyz[1]), z=float(xyz[2])),
                            Point(x=float(xyz[0] + direction[0]),
                                  y=float(xyz[1] + direction[1]), z=float(xyz[2] + direction[2]))]
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.006, 0.012, 0.015
            arrow.color.r = 1.0 if index == 0 else 0.0
            arrow.color.g = 1.0 if index == 1 else 0.0
            arrow.color.b = 1.0 if index == 2 else 0.0
            arrow.color.a = 1.0
            markers.markers.append(arrow)

        for marker_id, plan, marker_name, color in (
            (2, target_plan, "approach_path", (0.1, 0.75, 1.0, 1.0)),
            (4, pre_plan, "pregrasp_path", (0.3, 1.0, 0.3, 1.0)),
            (3, return_plan, "return_path", (1.0, 0.75, 0.1, 1.0)),
        ):
            if plan is None:
                continue
            line = Marker()
            line.header.frame_id = self.base_frame
            line.header.stamp = stamp
            line.ns = marker_name
            line.id = marker_id
            line.type = Marker.LINE_STRIP
            line.action = Marker.ADD
            line.pose.orientation.w = 1.0
            line.scale.x = 0.008
            line.color.r, line.color.g, line.color.b, line.color.a = color
            line.points = self.trajectory_tcp_points(plan)
            markers.markers.append(line)

        self.last_markers = markers
        self.target_path_pub.publish(markers)
        print(
            "Published target and planned paths to the RViz MarkerArray: "
            "/piper_pick_up/target_and_path_markers"
        )

    def execute_plan(self, plan, label):
        self.verify_obstacles()
        result = self.robot.execute(plan.trajectory, controllers=[])
        error_code = getattr(result, "val", None)
        if not result or (error_code is not None and error_code != 1):
            print(f"{label} execution failed (MoveIt error code: {error_code}).")
            return False
        return True


    def capture_start_state(self):
        """Record the live joint state at startup as the task's start and return state.

        MoveIt can need a few seconds after launch to receive the first joint states, so retry.
        """
        error = None
        for attempt in range(8):
            if attempt:
                print("Waiting for the arm's joint states...", flush=True)
                time.sleep(1.0)
            error = None
            try:
                self.planning.set_start_state_to_current_state()
                self.start_state = self.planning.get_start_state()
            except RuntimeError as exc:
                error, self.start_state = exc, None
            if self.start_state is not None:
                break
        if error is not None:
            print(f"Could not record the arm's startup position: {error}. Is bringup running "
                  "(ros2 topic hz /joint_states)?")
            return False
        if self.start_state is None:
            print("Could not record the arm's startup position from MoveIt. Is bringup running "
                  "(ros2 topic hz /joint_states)?")
            return False
        print("Recorded the arm's current joint position as the task start and return target.")
        return True

    def run(self):
        deadline = time.monotonic() + 8.0
        while True:
            try:
                self.verify_obstacles()
                break
            except RuntimeError:
                if time.monotonic() >= deadline:
                    raise
                time.sleep(0.2)
        if not self.capture_start_state():
            return False
        from .anygrasp_task import run_anygrasp
        return run_anygrasp(self)

    def shutdown(self):
        if self.gripper:
            self.gripper.close()
        self.robot.shutdown()
        self.tf_listener.unregister()
        self.node.destroy_node()


def main(args=None):
    rclpy.init(args=args)
    app = None
    exit_code = 1
    try:
        app = PickUp()
        exit_code = 0 if app.run() else 1
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, TransformException) as exc:
        print(f"Startup/configuration failed: {exc}")
        exit_code = 2
    except (KeyboardInterrupt, EOFError):
        print("Canceled by user or closed input.")
        exit_code = 130
    finally:
        try:
            if app:
                app.shutdown()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
