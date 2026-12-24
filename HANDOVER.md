# Robot-to-human handover on the AgileX PiPER H

This guide covers the full handover task:

1. Detect an object on the table, wherever it is.
2. Grasp it and lift it.
3. Detect the person's hand and bring the object to it.
4. Release the object when the hand holds it.
5. Return to the start position.

It lists every command needed, in the order you run them.

> **Safety:** the arm moves on its own once a plan succeeds. Keep the
> emergency STOP within reach, start with an empty workspace, and test the
> handover with a stationary substitute (a glove on a stand) before a real
> person. The person's body is not part of collision checking, and the hand is
> not tracked while the arm is moving.

## Contents

- [Hardware and software](#hardware-and-software)
- [How it works](#how-it-works)
- [One-time setup](#one-time-setup)
- [Run the handover (5 terminals)](#run-the-handover-5-terminals)
- [Grasp backends](#grasp-backends)
- [Useful parameters](#useful-parameters)
- [After a STOP or power cycle](#after-a-stop-or-power-cycle)
- [Updating the code](#updating-the-code)
- [Troubleshooting](#troubleshooting)
- [Status](#status)

## Hardware and software

| Item | Used here |
| --- | --- |
| Arm | AgileX PiPER H, firmware S-V1.9-1, AgileX gripper (max opening 70 mm) |
| Camera | Intel RealSense D435, fixed beside the arm (eye-to-hand) |
| Computer | Ubuntu 24.04, ROS 2 Jazzy, NVIDIA GPU (needed only for AnyGrasp) |
| Connection | USB-CAN adapter on `can0`, 1 Mbps |

Folders used on the computer:

| Path | What it is |
| --- | --- |
| `~/agilex_arm_project` | This repository |
| `~/agx_arm_ws` | ROS 2 workspace that builds and runs the packages |
| `~/venvs/hand_landmarker` | Python environment and model for the hand detector |
| `~/anygrasp_sdk` | AnyGrasp SDK, license and checkpoint (optional) |
| `~/miniconda3/envs/anygrasp` | Conda environment for AnyGrasp (optional) |

## How it works

| Step | Code | What happens |
| --- | --- | --- |
| Camera | `realsense2_camera` | Colour, aligned depth and point cloud |
| Calibration | `auto_calibration` | Publishes the camera-to-robot transform |
| Arm + MoveIt | `piper_bringup` | Driver, MoveIt, RViz, virtual table |
| Hand detector | `hand_landmarker/hand_landmarker_node.py` | MediaPipe hand landmarks → `/hand_landmarker/palm`, `/hand_landmarker/points` |
| Task | `piper_pick_up` (`pick_up`) | Object selection, grasp, lift, handover, release, return |

Inside `pick_up`:

1. **Pick the object.** You click the object in the operator window. The camera points
   around it are captured.
2. **Find grasps.**
   - `depth_grasp.py` (no GPU) or AnyGrasp proposes many grasps: top-down, tilted
     15–45° from several sides, and side grasps for tall objects.
   - The rest of the camera scene (minus the table, the object and the robot)
     becomes obstacle boxes in MoveIt (`scene_obstacles.py`).
3. **Plan and grasp.**
   - Each grasp gets a fast IK and collision check first.
   - Then MoveIt plans to the pre-grasp pose, followed by a straight approach,
     close, a straight lift, and a return.
   - If the gripper closes fully, the object was missed. The arm opens, lifts,
     returns and retries with a fresh capture (`grasp_retries`).
4. **Hand over.**
   - Several hand-reachable poses near the detected palm are tried
     (`handover_targets.py`), and the first that plans is executed.
5. **Release.**
   - In `release_mode:=auto`, the gripper opens when hand points touch the
     object for `touch_hold_seconds`.
   - It also opens when the hand disappears behind the object right after
     touching it (`hidden_hand_seconds`).
   - The operator window buttons always work too.
6. **Return** to the start position.

## One-time setup

### 1. ROS 2, driver and camera

Follow [ROS2+driver/agilex_ros2_setup.zh-TW.md](ROS2+driver/agilex_ros2_setup.zh-TW.md)
to install ROS 2 Jazzy, the AgileX SDK and the RealSense driver.

### 2. Workspace

The packages in this repository are built in `~/agx_arm_ws`. Link the task package
into the workspace so changes in the repository are used directly:

```bash
mkdir -p ~/agx_arm_ws/src
```

```bash
ln -s ~/agilex_arm_project/piper_pick_up ~/agx_arm_ws/src/piper_pick_up
```

The other packages (`piper_bringup`, `agx_arm_ros`, `auto_calibration`,
`moveit_scene`, `realsense-ros`, …) must also be in `~/agx_arm_ws/src` (copied or
linked the same way). Then build:

```bash
cd ~/agx_arm_ws && colcon build --symlink-install && source install/setup.bash
```

Add the workspace to every new terminal:

```bash
echo "source ~/agx_arm_ws/install/setup.bash" >> ~/.bashrc
```

### 3. CAN interface

Plug in the USB-CAN adapter and the arm power, then:

```bash
sudo ip link set can0 up type can bitrate 1000000
```

```bash
ip -details link show can0
```

The interface must show `UP`. This has to be repeated after every reboot or
replug.

### 4. Hand-eye calibration

Calibrate once with `auto_calibration` (see its
[README](auto_calibration/README.md)). The saved result is named
`piper_h_realsense_eob` and is loaded in terminal 2 below. Re-calibrate whenever
the camera is moved.

Measured accuracy here: about 4.5 mm near the calibration samples, 21–30 mm far
away from them. Keep objects in the area where you calibrated.

### 5. Hand detector environment

The detector uses ROS (`rclpy`, `cv_bridge`) and MediaPipe, so the environment
must also see the system ROS packages:

```bash
source /opt/ros/jazzy/setup.bash && python3 -m venv --system-site-packages ~/venvs/hand_landmarker
```

```bash
source ~/venvs/hand_landmarker/bin/activate && pip install mediapipe
```

```bash
mkdir -p ~/venvs/hand_landmarker/models && wget -O ~/venvs/hand_landmarker/models/hand_landmarker.task https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task
```

### 6. AnyGrasp (optional)

The default `depth` grasp backend needs no GPU and no license. AnyGrasp is
optional and gives learned grasps. It is installed outside Docker in a conda
environment.

1. Clone the SDK:

   ```bash
   git clone https://github.com/graspnet/anygrasp_sdk.git ~/anygrasp_sdk
   ```

2. Get the machine feature id. Send it to the AnyGrasp authors to request a
   license:

   ```bash
   cd ~/anygrasp_sdk/license_registration && python3 -c "from gsnet import get_feature_id; get_feature_id()"
   ```

3. Put the license folder they send into both
   `~/anygrasp_sdk/license_registration/license` and
   `~/anygrasp_sdk/grasp_detection/license`.
4. Copy the matching `gsnet` build (for Python 3.12: the `cpython-312` `.so`)
   into `~/anygrasp_sdk/grasp_detection/` as `gsnet.so`.
5. Install the CUDA toolkit 12.8 and Miniconda (`~/miniconda3`), then create the
   environment:

   ```bash
   source ~/miniconda3/bin/activate && conda create -n anygrasp python=3.12 -y && conda activate anygrasp && unset PYTHONPATH
   ```

   ```bash
   pip install torch --index-url https://download.pytorch.org/whl/cu128
   ```

6. Build MinkowskiEngine for your GPU. Use the `chenxi-wang/MinkowskiEngine`
   fork, branch `cuda-12-1`, and set `TORCH_CUDA_ARCH_LIST` to your GPU's
   compute capability, for example `12.0` for RTX 50xx.
7. Install the SDK's `pointnet2` and `requirements.txt`.
8. Download `checkpoint_detection.tar` from the link the authors send and place
   it at `~/anygrasp_sdk/grasp_detection/log/checkpoint_detection.tar`.

Check the install:

```bash
source ~/miniconda3/bin/activate && conda activate anygrasp && unset PYTHONPATH && python -c "import torch, MinkowskiEngine; print(torch.__version__, torch.cuda.is_available())"
```

Use AnyGrasp with `-p anygrasp_backend:=conda` (see
[Grasp backends](#grasp-backends)). Run `pick_up` itself from a normal ROS
terminal, not inside conda. It starts the conda Python by itself.

## Run the handover (5 terminals)

Open five terminals. In each one, make sure the workspace is sourced:

```bash
source ~/agx_arm_ws/install/setup.bash
```

**Terminal 1: camera**

```bash
ros2 launch realsense2_camera rs_launch.py align_depth.enable:=true pointcloud.enable:=true
```

**Terminal 2: camera-to-robot calibration**

```bash
ros2 launch auto_calibration publish.launch.py name:=piper_h_realsense_eob tracking_root_frame:=camera_link
```

**Terminal 3: arm, MoveIt and RViz**

```bash
ros2 run piper_bringup bringup can_port:=can0 effector_type:=agx_gripper
```

**Terminal 4: hand detector**

```bash
source ~/venvs/hand_landmarker/bin/activate && python3 ~/agilex_arm_project/hand_landmarker/hand_landmarker_node.py
```

**Terminal 5: the task**

First run plan-only. The arm does not move; you only see the plans in RViz:

```bash
ros2 run piper_pick_up pick_up --ros-args -p anygrasp_backend:=depth -p plan_only:=true
```

When the plans look right, stop it with `Ctrl+C` and run the real task:

```bash
ros2 run piper_pick_up pick_up --ros-args -p anygrasp_backend:=depth -p plan_only:=false -p touch_distance:=0.08 -p touch_hold_seconds:=0.5
```

In the operator window:

1. Click the object you want handed over and confirm the grasp.
2. The arm grasps, lifts and returns.
3. Hold your hand open in front of the camera. The arm brings the object to it.
4. Take hold of the object. The gripper opens by itself, or press the release button.
5. The arm returns to the start position.

Lines to look for in terminal 5:

| Log line | Meaning |
| --- | --- |
| `Obstacle avoidance: N camera points -> M obstacle boxes` | Scene obstacles were added |
| `Rejected quickly: ...` | Grasps dropped by the IK / collision pre-check |
| `Grasp check: object held` | Grasp succeeded |
| `GRASP MISSED` | Fingers closed fully; the arm opens, returns and retries |
| `hand hidden behind the object` | Release triggered by a hidden hand after touching |

Stop everything with `Ctrl+C` in each terminal, terminal 5 first.

## Grasp backends

Choose with `-p anygrasp_backend:=...`.

| Value | Needs | Notes |
| --- | --- | --- |
| `depth` | Nothing extra | Geometric grasps from the depth point cloud. Recommended to start. |
| `conda` | AnyGrasp installed as above | Learned grasps, GPU. |
| `docker` | AnyGrasp Docker image `anygrasp-fixed` | See [docker+anygrasp](docker+anygrasp/README.md). |

AnyGrasp plan-only test:

```bash
ros2 run piper_pick_up pick_up --ros-args -p anygrasp_backend:=conda -p plan_only:=true
```

## Useful parameters

Add any of these as `-p name:=value` after `--ros-args`.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `plan_only` | `false` | `true` = plan and show only, never move |
| `anygrasp_backend` | `docker` | `depth`, `conda` or `docker` |
| `max_velocity_scaling_factor` | `0.1` | Arm speed (0–1) |
| `max_acceleration_scaling_factor` | `0.1` | Arm acceleration (0–1) |
| `release_mode` | `auto` | `auto` = open on touch; `button` = only the release button |
| `touch_distance` | `0.06` | How close (m) hand points must be to the object to count as touching |
| `touch_hold_seconds` | `1.0` | How long the touch must last before release |
| `hidden_hand_seconds` | `1.5` | A hand hidden this long right after touching counts as holding |
| `handover_vertical_offset` | `0.10` | Height (m) of the object above the palm |
| `handover_min_radius` / `handover_max_radius` | `0.15` / `0.40` | Allowed hand distance from the robot base (m) |
| `handover_min_z` / `handover_max_z` | `0.08` / `0.45` | Allowed hand height (m) |
| `scene_obstacles` | `true` | Turn camera obstacles on/off |
| `obstacle_voxel` / `obstacle_padding` | `0.02` / `0.01` | Obstacle box size and safety margin (m) |
| `pregrasp_distance` | `0.05` | Distance (m) of the straight approach before closing |
| `lift_distance` | `0.08` | Straight lift (m) after closing |
| `grasp_max_plans` | `8` | Full plans tried per attempt |
| `grasp_retries` | `2` | New tries after a missed grasp |
| `retry_confirm` | `true` | Ask in the window before each retry |

## After a STOP or power cycle

Re-enable the arm (with terminal 3 running):

```bash
ros2 service call /control_enable std_srvs/srv/SetBool "{data: true}"
```

```bash
ros2 service call /enable_agx_arm std_srvs/srv/SetBool "{data: true}"
```

After a power cycle, also bring `can0` up again (see [CAN interface](#3-can-interface)).

## Updating the code

Get the latest version:

```bash
cd ~/agilex_arm_project && git checkout main && git pull
```

Rebuild the task package after any change:

```bash
cd ~/agx_arm_ws && colcon build --packages-select piper_pick_up && source install/setup.bash
```

Try new changes on a separate branch, and merge them into `main` only after they work on the arm:

```bash
cd ~/agilex_arm_project && git checkout -b my-test-branch
```

```bash
git checkout main && git merge my-test-branch && git push
```

## Troubleshooting

| Problem | Fix |
| --- | --- |
| `can0` not found or `DOWN` | Check the USB-CAN cable and run the `ip link set can0 up` command again |
| Arm does not move after STOP | Run the two enable services above |
| Object or hand appears in the wrong place in RViz | Terminal 2 is not running, or the camera moved: re-calibrate |
| No hand detected | Check terminal 4 is running and `ros2 topic hz /hand_landmarker/palm` shows messages; keep the open palm facing the camera |
| Handover plan fails | Hold the hand closer, between 15 and 40 cm from the robot base, and 8–45 cm high |
| `GRASP MISSED` on every try | Object too thin or far from the calibration area; try the `conda` backend |
| Start state in collision | Obstacle boxes overlapped the arm; the code retries without them. Clear the area around the arm |
| `conda: command not found` | Run `source ~/miniconda3/bin/activate` first |
| Arm jerks or commands fight each other | Another program (for example a pyAgxArm script) is also talking to the arm over CAN. Run only one at a time |

## Status

- Working on the arm: object selection, depth grasp, lift, handover to a
  detected hand, automatic release on touch, return to start.
- Tested offline only, still to be confirmed on the arm: hidden-hand release,
  camera obstacle avoidance, multi-angle grasps and grasp retries.
- Not verified: grasp force; safety with a real person in the workspace.
