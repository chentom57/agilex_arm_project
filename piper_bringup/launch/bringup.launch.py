"""Piper H MoveIt bringup. Mock mode is the default; hardware must be explicit."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mock = LaunchConfiguration('mock')
    effector = LaunchConfiguration('effector_type')
    camera = LaunchConfiguration('launch_camera')
    table = LaunchConfiguration('virtual_table_enabled')
    table_z = LaunchConfiguration('virtual_table_z')
    args = [
        DeclareLaunchArgument('mock', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('can_port', default_value='can0'),
        DeclareLaunchArgument('effector_type', default_value='agx_gripper', choices=['none', 'agx_gripper']),
        DeclareLaunchArgument('tcp_offset', default_value='[0.0, 0.0, 0.10425, 0.0, 0.0, 0.0]'),
        DeclareLaunchArgument('launch_camera', default_value='auto', choices=['auto', 'true', 'false'],
                              description='Auto starts RealSense in real mode, or explicitly true/false'),
        DeclareLaunchArgument('enable_pointcloud', default_value='false', choices=['true', 'false'],
                              description='Enable MoveIt point cloud octomap after camera TF calibration'),
        DeclareLaunchArgument('use_rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('virtual_table_enabled', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('virtual_table_z', default_value='-0.02'),
    ]
    simulated = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('agx_arm_moveit'), 'launch', 'demo.launch.py'])),
        condition=IfCondition(mock), launch_arguments={'arm_type': 'piper_h', 'effector_type': effector, 'tcp_offset': LaunchConfiguration('tcp_offset'), 'follow': 'false', 'enable_pointcloud': LaunchConfiguration('enable_pointcloud'), 'use_rviz': LaunchConfiguration('use_rviz')}.items())
    real = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('agx_arm_ctrl'), 'launch', 'start_single_agx_arm_moveit.launch.py'])),
        condition=UnlessCondition(mock), launch_arguments={'arm_type': 'piper_h', 'effector_type': effector, 'tcp_offset': LaunchConfiguration('tcp_offset'), 'can_port': LaunchConfiguration('can_port'), 'auto_enable': 'false', 'startup_control_enabled': 'false', 'follow': 'true', 'enable_pointcloud': LaunchConfiguration('enable_pointcloud')}.items())
    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare('realsense2_camera'), 'launch', 'rs_launch.py'])),
        condition=IfCondition(PythonExpression([
            "'", camera, "' == 'true' or ('", camera, "' == 'auto' and '", mock, "' == 'false')"
        ])), launch_arguments={'pointcloud.enable': 'true', 'align_depth.enable': 'true'}.items())
    scene = Node(package='moveit_scene', executable='virtual_table', condition=IfCondition(table),
                 parameters=[{'base_frame': 'base_link', 'table_z': table_z}])
    return LaunchDescription(args + [simulated, real, realsense, scene])
