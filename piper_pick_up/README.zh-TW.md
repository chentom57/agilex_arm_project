# Piper H 即時相機 AnyGrasp 夾取

此套件由 UR3 專案移植，使用 Piper H、原廠 AgileX 夾爪、RealSense、MoveIt 和 AnyGrasp Docker。預設 `plan_only:=false`，GUI 確認後會執行手臂及夾爪動作；可指定 `plan_only:=true` 只規劃。移植尚未經完整實機抓取驗證。

## 啟動

在手臂與相機連線正常、控制已準備好的情況下啟動 bringup：

```bash
source /opt/ros/jazzy/setup.bash
source ~/agx_arm_ws/install/setup.bash
ros2 run piper_bringup bringup can_port:=can0 effector_type:=agx_gripper
```

在另一個終端啟動一個實際安裝對應的手眼 TF publisher（若已發布則不要重複）：

```bash
source /opt/ros/jazzy/setup.bash
source ~/agx_arm_ws/install/setup.bash
ros2 launch auto_calibration publish.launch.py name:=piper_h_realsense_eob tracking_root_frame:=camera_link
```

確定 `anygrasp-fixed` 容器及 SDK、權重和授權可使用後，在另一個終端：

```bash
source /opt/ros/jazzy/setup.bash
source ~/agx_arm_ws/install/setup.bash
sudo -v
ros2 run piper_pick_up pick_up
```

開啟影像視窗後選矩形對角，Enter 確認；檢視候選與路徑，確認後將執行。只規劃請加入 `--ros-args -p plan_only:=true`。若 Docker 可不使用 sudo，可加入 `--ros-args -p docker_use_sudo:=false`。

## 機械手與夾爪設定

規劃群組為 `arm`，末端為 `tcp_link`；模型 TCP 相對 flange 的預設偏移是 0.10425 m。目標使用 `tcp_link`，不再額外疊加 UR3 的 tool0 偏移。啟動時比對運行中 MoveIt 的 URDF/SRDF，不一致便停止。

[工具設定](config/grasp_tool.example.json)的 `max_opening_m` 暫設 0.07 m；AgileX 夾爪可能設定 0.07 或 0.10 m，使用前需確認實際行程。`grasp_to_tcp_rotation` 以模型的 +Z 接近方向及 Y 軸夾爪開合方向建立，仍須在 RViz 檢查與實際夾爪方向一致。

預設 `plan_only:=false`，會在 GUI 確認後執行手臂及 ROS 夾爪控制。夾爪經 `/gripper_controller/follow_joint_trajectory`，此控制器的成功只代表控制器接受模擬軌跡，程式另檢查實際開口回饋，但無法證明夾持力或抓取成功。

## 規劃場景

bringup 預設啟用虛擬桌面，桌面頂面預設為 `base_link` Z=-0.02 m，厚 0.01 m，需與實際桌面高度比對。若有墊高或桌面不同高度，啟動 bringup 時使用 `virtual_table_z:=高度`（公尺，相對 base_link）。pickup 會檢查桌面碰撞物件存在於 move_group 和 pickup 的規劃場景。

目前預設停用點雲 Octomap 避障，但相機點雲仍用於 AnyGrasp。桌面以外的實體障礙物不會因點雲自動納入規劃。夾爪碰撞網格會參與 MoveIt 碰撞檢查，夾持物體不會自動附加為碰撞物件；返回起點也沒有強制沿接近軸撤退。

## 主要參數

- `plan_only`：預設 `false`；設為 `true` 只規劃。
- `gripper_backend`：預設 `ros`，`none` 略過夾爪。
- `grasp_tool_config`：工具座標、夾爪寬度 JSON。
- `pointcloud_topic`：預設 `/camera/camera/depth/color/points`。
- `color_image_topic`：預設 `/camera/camera/color/image_raw`。
- `docker_container`：預設 `anygrasp-fixed`。
- `pregrasp_distance`：預設 0.05 m。
- `max_velocity_scaling_factor`、`max_acceleration_scaling_factor`：預設 0.1。

本程式無法處理示教切換或關節通訊故障；先確認 bringup、手臂及手眼 TF 正常。


## 執行期間停止任務

執行期間的相機視窗提供 `STOP TASK` 按鈕與 `S` 快捷鍵；關閉視窗也會請求停止。程式會關閉 `/control_enable`、呼叫 driver 的 `/emergency_stop` 保持命令、請求取消手臂及夾爪 action，並終止後續任務；不會自動恢復。服務回應不代表手臂確實停下。此功能不是安全級緊急停止，取決於 GUI、ROS、CAN 和驅動是否正常；需依實機的硬體安全停止程序操作。按下後確認手臂與負載狀態，外部控制 gate 不會自動開回。此功能僅經隔離模擬測試，尚未經實機驗證。

規劃成功後，GUI 會顯示所選候選的全部候選分數排名、開口篩選後嘗試排名、候選 ID、分數、開口寬度，以及 base_link 下 TCP 的 XYZ（公尺）和 RPY（度，XYZ Euler）。plan-only 模式也會停留顯示結果。

## Hand handover status

The hand landmarker runs separately in `~/venvs/hand_landmarker` using `~/agx_arm_ws/hand_landmarker/hand_landmarker_node.py`. After pick and return, the GUI counts down five seconds before capturing a fresh palm point. The current handover goal is 10 cm above the captured palm, using the current TCP orientation. A failed plan triggers another capture; a successful plan is automatically executed only after the pre-execution freshness and displacement checks. Gripper release requires GUI confirmation.

Handover planning has repeatedly failed and physical handover is not validated. The hand and person are not collision objects, hand motion is not monitored during execution, and TCP distance excludes the gripper and carried object. Test with a stationary substitute and no person in the workspace.
