# Project instructions

- Save final PowerPoint presentations (PPT/PPTX) created or updated for this project under `/home/chentom/Desktop/weekly-report/`.
- Deliver report scripts as plain-text `.txt` or Word `.docx`; default to `.txt`, not Markdown. Save each script with its presentation in the corresponding dated report folder under `/home/chentom/Desktop/weekly-report/`. Use `.docx` when the user requests it.

## Language

- Maintain the desktop project README documentation in both English and Traditional Chinese; keep both language versions consistent. Write other project documentation and explanatory materials in English.
- Write program-facing and user-facing prompts, messages, labels, and help text in English. Preserve technical identifiers and existing external interface names unless a change is explicitly requested.
- An explicit user instruction for a particular language takes precedence for that task.

## AgileX source synchronization

- The desktop project at `/home/chentom/Desktop/robot_arm_agilex` is the primary location for developing and maintaining the project. `/home/chentom/agx_arm_ws` is the ROS 2 workspace for building and running it. These are independent copies and do not synchronize automatically.
- After changing shared source code, identify which copy contains the intended changes, then synchronize them to the other copy. Preview the changes before applying them. Never overwrite newer changes with an older copy; compare and merge when both sides have changes.
- Maintain README files, guides, and other project documentation only in the desktop project. Do not synchronize documentation in either direction. Existing workspace README and LICENSE files may be required by package builds; retain them for that purpose, but do not treat them as the maintained user documentation or delete them indiscriminately. Manage each `AGENTS.md` independently; do not overwrite one with the other.
- The commands below default to desktop → workspace. To synchronize in the opposite direction, exchange `agx_sync_from` and `agx_sync_to`. Use them only for corresponding packages in both locations. These commands do not delete extra destination files: review renames and deletions individually before applying them. Do not synchronize Git metadata, build artifacts, data, or calibration results.

```bash
agx_sync_from="$HOME/Desktop/robot_arm_agilex"
agx_sync_to="$HOME/agx_arm_ws/src"
# For workspace → desktop, exchange the two paths above.
for agx_sync_pkg in piper_bringup piper_pick_up moveit_scene auto_calibration easy_handeye2 easy_handeye2_msgs agx_arm_ros realsense-ros handeye_calibration_ros; do
  test -d "$agx_sync_from/$agx_sync_pkg" || continue
  rsync -ainc --exclude='.git' --exclude='__pycache__' --exclude='*.pyc' --exclude='AGENTS.md' --exclude='README*' --exclude='readme*' --exclude='*.md' --exclude='*.rst' --exclude='docs/' "$agx_sync_from/$agx_sync_pkg/" "$agx_sync_to/$agx_sync_pkg/"
done
# Review the preview and direction. Then replace -ainc with -aic and rerun the loop.
```

The hand-landmarker node is in workspace `hand_landmarker/`, outside `src/`. Preview desktop → workspace synchronization as follows; exchange the paths for the reverse direction.

```bash
rsync -ainc --exclude='__pycache__' --exclude='*.pyc' --exclude='AGENTS.md' --exclude='README*' --exclude='readme*' --exclude='*.md' --exclude='*.rst' --exclude='docs/' "$HOME/Desktop/robot_arm_agilex/hand_landmarker/" "$HOME/agx_arm_ws/hand_landmarker/"
# After reviewing the preview, replace -ainc with -aic and rerun.
```
