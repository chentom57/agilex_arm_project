# Source snapshot

Created 2026-12-05 from the local machine. This directory is independent and does not automatically track upstream or the active workspace.

- Original `~/Desktop/robot_arm`: commit `b8706b7236639aa4d83e0e7dd7fb8b5c28d21997`, including local uncommitted changes present at copy time. The duplicate UR3 packages were removed from the AgileX snapshot on 2026-12-10; the original UR3 projects remain separate.
- `~/agx_arm_ws/src/agx_arm_ros`: commit `747d0722074d4cebc095d8d44f3ef68d2023ba6f`, including local changes to `scripts/agx_arm_install_deps.sh` and `src/agx_arm_ctrl/agx_arm_ctrl/agx_arm_ctrl_single_node.py`.
- `~/pyAgxArm`: commit `d90e234ba8e408cfa964b38aa9120b3131fc9f85`, clean at copy time; Git and build metadata omitted.
- `~/agx_arm_ws/src/realsense-ros`: local source copy has no Git metadata available; exact commit not determined.
- `piper_bringup`, `moveit_scene`, `auto_calibration`, `easy_handeye2` and `easy_handeye2_msgs`: copied from active workspace, including local changes; no version inferred.
- `grounded_sam2`: copied from local prototype without weights, cache, inputs or outputs.

Git metadata, Python bytecode caches and `.codex-report-build` were omitted. On 2026-12-10 the active workspace versions were compared and synchronized into this snapshot, including the newer bringup and the official handeye_calibration_ros package. Desktop documentation updates were copied back to the workspace easy_handeye2. The AGENTS.md instructions and historical data were retained. The two directories remain independent.
