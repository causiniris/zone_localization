# zone_localization (ROS 2 Jazzy / Ubuntu 24.04)

单包集成链路：  
**定位输入（模拟器/雷达） -> 区域判定 -> 行为路由 -> 串口下发**

本项目采用与 `LANDRYCOLIN/line_following` 一致的仓库组织方式：  
仓库根目录就是 colcon 工作区根目录，ROS 包位于 `src/zone_localization/`。

---

## 1. 目录结构（规范版）

```text
zone_localization/                  # 仓库根（也是工作区根）
├── README.md                
├── src/                            
│   └── zone_localization/          # ROS 2 包
│       ├── CMakeLists.txt
│       ├── package.xml
│       ├── include/
│       ├── src/
│       │   ├── zone_manager_node.cpp
│       │   ├── behavior_router_node.cpp
│       │   ├── mcu_bridge_node.cpp
│       │   ├── lidar_localizer_node.cpp
│       │   └── pose_simulator_node.cpp
│       ├── config/
│       │   ├── zone_manager_red.params.yaml
│       │   ├── zone_manager_blue.params.yaml
│       │   ├── zones_red.yaml
│       │   ├── zones_blue.yaml
│       │   ├── mcu_bridge.yaml
│       │   ├── lidar_localizer.yaml
│       │   └── pose_simulator.yaml
│       ├── launch/
│       │   └── zone_system.launch.py
│       ├── scripts/
│       │   └── generate_mock_map.py
│       └── maps/
│           ├── red_half.pgm / red_half.yaml
│           └── blue_half.pgm / blue_half.yaml
├── build/
├── install/
└── log/
```

---

## 2. 编译

在仓库根目录执行：

```bash
cd ~/zone_localization
colcon build --packages-select zone_localization
source install/setup.bash
```

---

## 3. 生成地图（红/蓝半场）

```bash
cd ~/zone_localization
python3 src/zone_localization/scripts/generate_mock_map.py --side red
python3 src/zone_localization/scripts/generate_mock_map.py --side blue
```

输出文件在：

- `src/zone_localization/maps/red_half.pgm`
- `src/zone_localization/maps/red_half.yaml`
- `src/zone_localization/maps/blue_half.pgm`
- `src/zone_localization/maps/blue_half.yaml`

---

## 4. 启动模式

### 4.1 模拟器模式（当前推荐调区域判定）

```bash
ros2 launch zone_localization zone_system.launch.py \
  side:=red \
  use_pose_simulator:=true \
  use_tf:=false \
  enable_mcu_bridge:=true \
  serial_port:=/dev/pts/4
```

控制：
- `W/A/S/D` 或 方向键：平移
- 鼠标左键：设置位置
- `Q/E`：调整 yaw
- `R`：yaw 归零

---

### 4.2 雷达定位模式（联调定位）

```bash
ros2 launch zone_localization zone_system.launch.py \
  side:=red \
  use_pose_simulator:=false \
  use_tf:=true \
  map_yaml:=/home/causin/zone_localization/src/zone_localization/maps/red_half.yaml \
  enable_mcu_bridge:=false
```

---

## 5. 调试观察项

### 5.1 区域输出
```bash
ros2 topic echo /current_zone
ros2 topic echo /zone_event
```

### 5.2 定位输出
```bash
ros2 topic echo /localized_pose
ros2 run tf2_ros tf2_echo map base_link
```

### 5.3 串口链路（虚拟串口）
先创建：
```bash
socat -d -d pty,raw,echo=0 pty,raw,echo=0
```
假设得到 `/dev/pts/3` 和 `/dev/pts/4`，启动时用 `/dev/pts/4`，另一端监听：
```bash
cat /dev/pts/3 | xxd
```

---

## 6. 常见问题

### Q1: `No pose available (tf/fake_pose/fixed_pose)`
- 模拟器模式请确认 `use_pose_simulator:=true` 且 `use_tf:=false`
- 雷达模式请确认 tf 存在 `map -> base_link`

### Q2: `serial write failed: Resource temporarily unavailable`
- 通常是虚拟串口另一端未持续读取导致缓冲满
- 保持监听端常开（`cat /dev/pts/X | xxd`）
- 可把 `send_period_ms` 调大（如 50~100ms）

### Q3: 找不到脚本路径
- 当前规范下脚本路径是：
  `src/zone_localization/scripts/generate_mock_map.py`

---

## 7. 区域定义（red 默认）

- `ZONE_MAIN_A`: x=[0.0, 3.2], y=[0.0, 1.6]
- `ZONE_BUFFER`: x=[3.2, 3.8], y=[0.0, 1.6]
- `ZONE_MAIN_B`: x=[3.8, 5.2], y=[0.0, 1.6]

可在 `config/zones_red.yaml` / `config/zones_blue.yaml` 中调整。