# Piper H 視覺夾取專案

[English](readme.md)

本專案整合 AgileX Piper H、原廠夾爪、RealSense、ROS 2 Jazzy、MoveIt、手眼校正及 AnyGrasp。專案架構沿用原 `robot_arm` 的分類，整合 Piper H 應用程式與相關元件。

## 專案目標

取得相機影像與點雲，完成手眼校正、物件夾取與遞送研究。舊 UR3 工作區與桌面專案仍各自保留；不得將其 UR 或 Robotiq 控制直接用於 Piper H。

## 專案功能

| 功能 | 目前狀態 |
| --- | --- |
| 系統啟動 | `piper_bringup` 整合 driver、MoveIt、RViz、RealSense 與虛擬桌面，互動入口有啟動與結束流程。互動入口不提供示教切換。 |
| 碰撞場景 | 虛擬桌面預設啟用，頂面 `base_link` Z = -0.02 m，須以現場量測確認；點雲 Octomap 預設不啟用。 |
| 手眼校正 | `auto_calibration`、`easy_handeye2` 及官方 `handeye_calibration_ros` 均已使用；不同相機與初始位置下的準確度仍需實際檢查。 |
| AnyGrasp 夾取 | `piper_pick_up` 已串接相機、Docker 推論、候選預覽、MoveIt 規劃、實機夾爪及 GUI。曾執行抓取和回程；抓取力未確認，整體仍在驗證。 |
| 人手辨識與遞送 | MediaPipe 節點使用主機虛擬環境與 RealSense 深度；手心快照、倒數及遞物規劃已接入 pickup。遞物規劃仍曾反覆失敗，未完成安全或實機交付驗證。 |
| 文字分割 | `grounded_sam2` 為獨立測試，尚未接入 pickup。 |

**操作注意：** pickup 的 `plan_only` 預設為 `false`，確認執行後會控制實體手臂。遞送目前擷取單次手心，規劃成功且執行前條件通過後會自動移動；移動途中不追蹤手，也沒有人體碰撞模型。TCP 目標在手心上方 10 cm，並不等於物品或夾爪距手 10 cm。先以固定替代物與空工作區測試，核對實體急停。

## 資料夾與工具

| 資料夾 | 內容 |
| --- | --- |
| `ROS2+driver` | [AgileX 安裝與 CAN 講義](ROS2+driver/agilex_ros2_setup.zh-TW.md)與 SDK 副本。 |
| `agx_arm_ros`、`realsense-ros` | driver、手臂模型、MoveIt 與相機原始碼副本。 |
| `piper_bringup`、`moveit_scene` | 啟動、相機及虛擬桌面。 |
| `auto_calibration`、`easy_handeye2`、`easy_handeye2_msgs` | 自動校正、服務與訊息。 |
| `handeye_calibration_ros` | 官方手眼校正程式副本。 |
| `piper_pick_up` | 即時相機、AnyGrasp 和夾取／遞送流程。 |
| `hand_landmarker` | 手掌辨識節點；模型與 Python 虛擬環境位於 `~/venvs/hand_landmarker`。 |
| `docker+anygrasp`、`grounded_sam2` | AnyGrasp 環境說明與獨立文字分割試作。 |
| `ik_trajectory_planning` | 原專案的規劃參考，未列為 Piper H 已驗證功能。 |

## 環境與資料位置

- 工作區 `~/agx_arm_ws`；相機為固定式 eye-on-base；預設 `piper_h`、`agx_gripper`、`can0`。
- 預設 IK 為 KDL；模型中的 `link6 → tcp_link` 為 +Z 0.10425 m，應核對實物。
- 自動校正紀錄位於 `~/.ros/auto_calibration/`；官方校正輸出與工作區內 `handeye_official_results/` 等實際資料需保留及確認版本。
- 手心截圖位於 `~/.ros/hand_captures/`；AnyGrasp 資料與容器位於 `~/anygrasp_docker`；模型權重、Docker image、虛擬環境與系統套件不在本副本中。

## 相依套件準備

參考 [AgileX 環境指南](ROS2+driver/agilex_ros2_setup.zh-TW.md)及各套件文件；來源紀錄見 [SOURCE_VERSIONS.md](SOURCE_VERSIONS.md)。

## 從零建構的閱讀順序

1. 設定 ROS 2 Jazzy、SDK、CAN 與 RealSense。
2. 核對模型、TCP 和 `moveit_scene` 桌面設定，閱讀 `piper_bringup` 正常啟動及關閉流程。
3. 啟動 bringup、檢查回饋及相機；依實際安裝進行並驗證手眼校正與 TF。
4. 準備 AnyGrasp 容器及授權；檢查 `piper_pick_up` 的 GUI、預覽及實體執行設定。
5. 需要人手辨識時，啟用 `~/venvs/hand_landmarker` 並執行工作區的 `hand_landmarker/hand_landmarker_node.py`。

先在相應套件 README 核對參數與操作。人機交付功能尚未完成可靠性驗證。

## 不同設備條件可驗證的範圍

模擬模式可檢查部分啟動與規劃；相機可檢查手部及標記辨識；完整精度、碰撞及實際抓取需要現場測試。模擬或規劃成功都不保證實機安全。

## 檔案名稱與用途

資料夾依原 `robot_arm` 的分類保留對應 Piper 套件。原 UR3 程式請參照 `~/Desktop/robot_arm` 與 `~/ur3_ws`；本副本不再另存 `legacy_ur3`、`ur3_bringup`、`ur3_moveit_scene`、`ur3_pick_up`。歷史 `log`、`output` 不是 Piper H 的驗證結果。
