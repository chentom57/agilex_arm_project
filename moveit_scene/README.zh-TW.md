# MoveIt 虛擬桌面

此套件在 MoveIt 規劃場景中加入水平長方體碰撞桌面，並發布 RViz 標記。預設在 `base_link` 下建立 4 × 4 公尺、厚 0.02 公尺的桌面，頂面為 Z = -0.01 公尺；實際高度必須依安裝重新量測。碰撞物件 ID 保留 `ur3_virtual_table_collision` 以相容原有程式。

Piper H bringup 預設不啟用桌面。模擬時可使用：

```bash
source /opt/ros/jazzy/setup.bash
source ~/agx_arm_ws/install/setup.bash
ros2 launch piper_bringup bringup.launch.py virtual_table_enabled:=true virtual_table_z:=-0.01
```

也可單獨執行 `ros2 run moveit_scene virtual_table`；需要運作中的 MoveIt 規劃場景。參數包括 `base_frame`、`table_z`、`table_extent` 和 `table_thickness`，單位均為公尺。
