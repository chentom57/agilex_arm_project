# Piper H：ROS 2、SDK 與 CAN 準備

本指南對應目前電腦的 `~/agx_arm_ws`；桌面專案資料夾是原始碼快照，不會自動改動工作區。切勿將快照整份加入已有相同套件的 `src`。

## 環境與來源

Ubuntu 24.04、ROS 2 Jazzy、pyAgxArm、agx_arm_ros ROS 2 driver、MoveIt、RealSense SDK/ROS 與 easy_handeye2_msgs 均需依各自文件安裝及建置。本資料夾中 `pyAgxArm/` 為 SDK 來源快照，不等於已安裝；`../agx_arm_ros/`、`../realsense-ros/` 為 ROS 套件來源。安裝時依環境與官方版本文件處理相依，不要重複放入同名 ROS 套件。Ubuntu 24.04 的系統 Python 有外部管理限制，先確認目前安裝方案再操作。

## CAN 與啟動

連接手臂及 USB-CAN，確認電源及現場安全，依實際裝置設定 `can0`、1 Mbps。檢查：

```bash
ip -details link show can0
```

若介面尚未啟動，且確認設備確實為 `can0`，可依官方 CAN 指南設定。介面 UP 不代表已收到手臂回饋。

```bash
source /opt/ros/jazzy/setup.bash
source ~/agx_arm_ws/install/setup.bash
ros2 run piper_bringup bringup can_port:=can0 effector_type:=agx_gripper
```

互動入口啟動後會嘗試使能馬達並打開控制接收；操作前確認姿態及工作區安全。詳細使用與 `q` 關閉流程見 [bringup](../piper_bringup/README.zh-TW.md)。直接關終端不保證馬達失能；通訊中斷時狀態可能未知。KDL 為目前預設，不需要載入 TRAC-IK 腳本。

## 驗證

新終端 source 相同環境後，可使用 `ros2 topic echo /feedback/motor_status --once`、`ros2 topic echo /feedback/joint_states --once` 及 `ros2 topic list` 檢查六軸與相機。確認實際 frame、TCP 偏移、馬達狀態及錯誤，不應只根據程序啟動成功判定硬體安全。

Piper SDK、ROS driver 的授權、版本及操作請參考 [pyAgxArm](pyAgxArm/README.md)、[agx_arm_ros](../agx_arm_ros/README_EN.md)；舊 `ur3_ros2_setup` 只作參考。
