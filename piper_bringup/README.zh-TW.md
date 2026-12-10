# Piper H bringup（移植中）

此套件根據原 UR3 講義先整合官方 Piper H MoveIt、RealSense 和共用桌面。預設使用 mock，不會連接實機；相機在實機模式預設啟動，模擬模式預設關閉；桌面預設啟用，頂面預設在 base_link Z=-0.02 m，厚度 0.01 m。官方模型包含 `agx_gripper`；預設 TCP 為 link6 的 +Z 0.10425 m，為模型手指網格根部與尖端軸向範圍的中點，需與實體夾爪及所需接觸位置核對。

```bash
source /opt/ros/jazzy/setup.bash
source ~/agx_arm_ws/install/setup.bash
ros2 launch piper_bringup bringup.launch.py
```

使用 `launch_camera:=true` 或 `launch_camera:=false` 可手動控制相機；`virtual_table_enabled:=true virtual_table_z:=-0.01` 加入虛擬桌面，桌面高度必須依實際安裝重新確認。模擬可加 `use_rviz:=false` 關閉 RViz。

實機模式尚未驗證：`mock:=false can_port:=can0` 使用官方 driver，並傳入 `auto_enable:=false`；仍需確認官方控制行為、CAN、韌體、速度、夾爪和安全空間。不要與其他 driver 同時控制手臂。校正與抓取程式尚未移植完成，不得使用舊 UR3 設定操作 Piper H。

## 實機互動式啟動與結束

互動入口會啟動實機 bringup，收到六軸新鮮回饋後要求使能，確認六軸已使能後開啟控制接收。啟動前請確認手臂姿態與周圍環境安全，避免其他控制程式發送運動指令。結束時在同一終端輸入 `q` 並按 Enter：

```bash
source /opt/ros/jazzy/setup.bash
source ~/agx_arm_ws/install/setup.bash
ros2 run piper_bringup bringup can_port:=can0 effector_type:=agx_gripper
```

該入口預設使用實機模式，只支援一台、根命名空間的手臂，並不啟用自動 control gate。使用前需已啟用 CAN；偵測到現有 driver 時不會啟動另一個。啟動驗證失敗時保留 bringup 供檢查，馬達與控制狀態可能已改變，不可假設失能。直接使用 `ros2 launch` 不會執行此自動使能流程。停止時先等手臂靜止，卸下物件並妥善支撐手臂及負載；輸入 `q` 並按 Enter 後，按任意鍵開始三秒倒數；倒數後依序關閉 `/control_enable`、呼叫 `/enable_agx_arm false`、檢查六軸非過期失能回饋；全部成功才關閉該 bringup 啟動的 driver、MoveIt、RViz 與相機。外部電源不會被切斷，夾爪狀態不在六軸檢查範圍。

服務失敗或回饋不完整會保留 bringup；若控制開關已成功關閉但後續失敗，控制仍維持關閉，請檢查現場與狀態後重試。若服務呼叫逾時，手臂的實際狀態可能已改變，不可假設仍使能。此功能只測過模擬服務，尚未在 Piper H 實機驗證。互動入口按 Ctrl+C 只提示輸入 q，不會關閉 bringup 或進行失能；關閉 RViz 也不會觸發結束。直接 `ros2 launch` 不使用此互動入口，不能輸入 q 來安全結束。終端關閉或收到 SIGHUP、SIGTERM 時，入口會盡力停止其啟動的背景程序，但不會失能馬達，也無法確認手臂狀態。強制終止（SIGKILL）、程序崩潰或斷電時無法保證清理，應檢查殘留程序與實機狀態。獨立啟動的相機節點不由此入口關閉。

## 相機點雲與碰撞場景

`enable_pointcloud:=false` 為預設：RealSense 仍發布點雲，但 MoveIt 不啟動點雲 Octomap 更新器。手眼校正前相機與手臂 TF 通常尚未連通，避免大量點雲等待 TF；此時不能依賴點雲避障。完成並發布經實際驗證的手眼校正後，可重新啟動 bringup 並加 `enable_pointcloud:=true`，確認 TF、點雲發布者／訂閱者及 Octomap 後才可評估避障。隨相機移動應重新校正。

啟動實機時，互動入口會先關閉 driver 的外部控制閘門，確認馬達回饋並使能後，把模擬軌跡控制器的六軸與夾爪狀態對齊最新實機回饋；對齊完成且差異檢查通過後才開啟閘門。失敗時閘門保持關閉，馬達可能仍已使能，請確認狀態。此流程尚需在實機驗證。
