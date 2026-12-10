# Piper H vision-guided pick-up

[繁體中文](readme.zh-TW.md)

This project follows the original `robot_arm` layout and integrates the Piper H application and supporting components.

## Project goal

Integrate AgileX Piper H, its factory gripper, RealSense, ROS 2 Jazzy, MoveIt, hand-eye calibration and AnyGrasp for vision-guided grasping and handover research.

## Features

- `piper_bringup` starts the robot driver, MoveIt, RViz, camera and virtual table; the interactive entry point does not switch teaching mode.
- `auto_calibration`, `easy_handeye2` and the official `handeye_calibration_ros` provide calibration workflows. Calibration accuracy depends on the actual camera and setup and must be verified.
- `piper_pick_up` integrates point-cloud capture, AnyGrasp Docker inference, grasp preview, planning, GUI and gripper control. Grasp and return have been exercised; grasp force is not verified.
- `hand_landmarker` detects hands using a separate Python virtual environment. Handover planning has repeatedly failed and has not been validated for safe physical handover.
- Grounded SAM 2 remains a separate experiment; point-cloud Octomap collision checking is disabled by default.

Pickup defaults to `plan_only=false`. Its handover snapshots a palm and automatically executes a successful plan after a pre-execution check; it does not track the hand during motion or include the human body in collision checking. Test with a stationary substitute and an empty robot workspace.

## Folders and tools

| Folder | Purpose |
| --- | --- |
| `ROS2+driver`, `agx_arm_ros`, `realsense-ros` | Setup, robot driver, model and camera sources. |
| `piper_bringup`, `moveit_scene` | Startup and collision scene. |
| `auto_calibration`, `easy_handeye2`, `easy_handeye2_msgs`, `handeye_calibration_ros` | Calibration workflows and messages. |
| `piper_pick_up`, `hand_landmarker` | Pick-up, hand detection and experimental handover. |
| `docker+anygrasp`, `grounded_sam2`, `ik_trajectory_planning` | Inference and planning resources. |

## Environment and data locations

The hand detector environment and model are in `~/venvs/hand_landmarker`; AnyGrasp files are in `~/anygrasp_docker`; captures and calibration results are stored separately. The default KDL solver, TCP offset and table height require verification against the installed hardware.

## Dependency setup

Read the [AgileX setup guide](ROS2+driver/agilex_ros2_setup.zh-TW.md) and package documentation. System packages, virtual environments, Docker images, licenses and model weights are not included in this desktop project.

## Start-from-scratch reading order

1. Set up ROS, CAN, robot SDK and RealSense.
2. Check the robot model, tool frame, table and bringup/shutdown procedure.
3. Verify camera-to-robot TF and hand-eye calibration on the actual setup.
4. Prepare AnyGrasp and inspect the pickup GUI and execution settings.
5. Launch the hand detector separately when needed.

## Validation by available equipment

Simulation and camera-only checks can validate individual components; they do not establish physical safety or calibration accuracy. Robot and handover behavior need separate validation on the actual installation.

## File inventory

The original UR3 work remains in `~/ur3_ws` and `~/Desktop/robot_arm`. This AgileX snapshot does not retain separate legacy UR3 control packages. Historical `log` and `output` are not Piper H validation records. See [source versions](SOURCE_VERSIONS.md).
