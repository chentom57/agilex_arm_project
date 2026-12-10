# Piper H 自動手眼校正（待實機驗證）

此套件由 UR3 專案移植，用 easy_handeye2、ArUco 與 MoveItPy 進行手眼校正並發布校正 TF。預設為固定相機（eye-on-base）、標記固定在手臂末端。已改用 Piper H、原廠 AgileX 夾爪模型、`arm` 規劃群組、`base_link` 和 `tcp_link`。原有的取樣策略沿用，尚未證實適合 Piper H 的工作空間。

目前工作區使用原本的 KDL IK 求解器，不需載入 TRAC-IK 腳本。

## 狀態與限制

- Piper H、相機、CAN、夾爪與標記尚未接入測試，不能視為已完成實機校正。預設 TCP 偏移為 link6 +Z 0.10425 m，按官方手指網格兩端中點估算；實機使用前仍須核對。
- 校正前會比對本程式與正在運作的 `/move_group` 的 URDF 和 SRDF；兩者的手臂、夾爪、TCP 設定不同會拒絕執行。只支援本 workspace 的 `piper_h` + `agx_gripper`、無 namespace 配置。
- 自動流程改為從起始姿態附近產生隨機候選，每個候選只規劃一次；先找到 20 個連續可規劃候選並確認返回起點可規劃，否則不開始動作。實際移動後須取得 20 個有效樣本且成功返回，才計算並儲存。可規劃不保證實際環境安全或標記可見；先驗證桌面高度、障礙物、固定方式、速度與緊急停止。
- easy_handeye2 原本跨姿態一致性閾值仍是診斷用的寬鬆設定，不能把計算成功視為校正精度已通過。需使用獨立實測驗證結果。
- 在此環境的 mock 測試中，預設零位的首個舊採樣姿態無 IK 解；需選擇合適起始姿態並檢查完整預規劃。MoveItPy 清理階段曾發生 segmentation fault；不得把異常結束視為成功。
- 載入 bringup 時如需碰撞桌面，請先依實際高度啟用。MoveIt 的點雲監測設定為 `/camera/camera/depth/color/points`；需要正確的相機到手臂 TF、實際點雲及完整場景驗證後，才能判斷碰撞場景是否包含相機資料。校正前不得依賴相機點雲避障。

## 模擬預檢（不移動、不採樣）

先在一個乾淨的終端啟動模擬，桌面高度範例不代表實物：

```bash
source /opt/ros/jazzy/setup.bash
source ~/agx_arm_ws/install/setup.bash
ros2 launch piper_bringup bringup.launch.py virtual_table_enabled:=true use_rviz:=true
```

另開終端：

```bash
source /opt/ros/jazzy/setup.bash
source ~/agx_arm_ws/install/setup.bash
ros2 run auto_calibration calibrate --preflight-only --joint-state-topic /control/joint_states
```

預檢只規劃，不會啟動 tracker、執行軌跡、取樣或儲存校正。可用 `--preflight-limit 1 --preflight-attempts 1` 快速檢查第一點；正式評估應檢查全部 20 點。模擬實際關節狀態 topic 是 `/control/joint_states`；實機預設是 `/feedback/joint_states`。

## 將來的實機校正

完成 CAN、相機、模型、TCP 與場景測試後，以安全的工作區與低速設定啟動 Piper bringup；準備好實際尺寸的 ArUco 標記。此版本尚未經實機驗證，先進行模擬與完整預檢，再使用自動校正。`--tcp-offset X Y Z RX RY RZ` 的值（公尺、弧度）必須與 bringup 的 `tcp_offset` 完全相同；修改 TCP 也需重新校正。

```bash
ros2 run auto_calibration calibrate --marker-size 0.04 \
  --tcp-offset 0 0 0.10425 0 0 0
```

這行只是語法範例，`0.04` 為標記邊長範例，TCP 數值為模型估算，均須核對實際配置。程式偵測到標記後會詢問；回答 yes 且隨機預檢達標後會連續自動移動，不會逐點再次詢問。預設輸出名稱 `piper_h_realsense_eob`，不沿用 UR3 校正資料。啟動時仍會依舊流程清理同一 ROS domain 中可辨識的舊校正程序與相同影像 topic 的 tracker；先確認這些程序可以停止。

已完成校正後可啟動發布器：

```bash
ros2 launch auto_calibration publish.launch.py name:=piper_h_realsense_eob tracking_root_frame:=camera_link
```

必須先確認相機提供內部 TF，且校正結果來自此 Piper H 實際安裝。更多 CLI 參數使用 `ros2 run auto_calibration calibrate --help`。

## 預檢紀錄與 TF

每次預檢會在 `~/.ros/auto_calibration/preflight/` 產生 JSON，記錄起點、每個採樣點的編號、偏移、姿態、規劃次數與失敗診斷，以及返回起點結果。檔案在每個步驟更新；中斷時保留已記錄內容，`in_progress` 表示該點尚無結果。

正式校正前須分別確認 `base_link → tcp_link`、`camera_link → camera_color_optical_frame` 和相機影像座標到 ArUco 標記的 TF。校正前相機與手臂座標樹可以尚未連接；完成校正並啟動發布器後，才使用校正結果發布 `base_link → camera_link`。在此之前不能依賴相機點雲作為手臂碰撞場景；不得用假設的零變換取代實際校正。

## X／Y 小角度比較（只規劃）

啟動 bringup 後，在另一個終端執行：

```bash
source /opt/ros/jazzy/setup.bash
source ~/agx_arm_ws/install/setup.bash
ros2 run auto_calibration calibrate --preflight-only --compare-rotations --preflight-attempts 1
```

測試工具座標 X、Y 軸各 ±10°、±20°、±35°，每個目標分別從實機目前回饋及上一個成功的連續規劃終點規劃；只規劃不移動、不取樣，也不代表正式校正的姿態或精度達標。實機目前狀態每次規劃時重新讀取，測試期間請保持手臂靜止。報告存在 `~/.ros/auto_calibration/preflight/compare_rotations_*.json`，中斷時保留已完成結果。IK 診斷使用服務的種子，不能作為每個起點絕對無解的證明；相機 TF 未連通時不得依賴點雲避障。此比較模式不改變正式隨機校正的候選。

## 隨機候選的無動作預檢

```bash
ros2 run auto_calibration calibrate --preflight-only --random-preflight --random-seed 42
```

每個候選只規劃一次，最多產生 120 個候選，尋找 20 個連續可規劃的姿態並檢查返回路徑；報告儲存在 `~/.ros/auto_calibration/preflight/`。正式模式使用相同種子 42，除非另指定 `--random-seed`；手臂起始姿態或場景改變時結果也會改變。預檢不能保證相機可見；正式模式在每個點要求新鮮的 ArUco TF 並檢查採樣結果，無法取樣的點不算成功。20 點成功與返回不代表校正精度或姿態分佈足夠，必須獨立驗證；相機 TF 未完成校正時不可依賴點雲避障。

校正用的獨立 MoveItPy 不啟動自己的點雲 Octomap 更新器；bringup 預設也不啟用點雲建圖，避免未校正 TF 造成點雲佇列堆積。這不保證實際環境無碰撞，需獨立確認場景。
