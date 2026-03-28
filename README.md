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
│       │   ├── pose_simulator.yaml
│       │   ├── slam_toolbox_mapping.yaml      # 在线建图参数
│       │   └── slam_toolbox_localization.yaml # 纯定位参数
│       ├── launch/
│       │   ├── zone_system.launch.py          # 原有启动（模拟器/雷达粗定位）
│       │   └── lidar_slam.launch.py           # 雷达-only SLAM 专用启动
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

---

## 8. 雷达-only SLAM 测试工作流（无机器人/无里程计）

本节介绍如何只用一台 **2D 激光雷达（YDX3YB-1 或其他）插在笔记本上**，在没有机器人底盘和里程计的情况下完成：

- 实时建图（mapping）
- 基于已有地图的宏观定位（localization）
- rosbag 录制 + 离线回放

---

### 8.1 环境依赖

安装 `slam_toolbox`（ROS 2 Jazzy / Humble 均适用）：

```bash
# 方式一：apt 安装（推荐）
sudo apt install ros-$ROS_DISTRO-slam-toolbox

# 方式二：rosdep（项目根目录）
rosdep install --from-paths src --ignore-src -r -y
```

验证安装：

```bash
ros2 pkg list | grep slam_toolbox
```

---

### 8.2 目录新增说明

```text
src/zone_localization/
├── config/
│   ├── slam_toolbox_mapping.yaml       # 在线建图参数
│   └── slam_toolbox_localization.yaml  # 纯定位参数（需配合已有 posegraph）
└── launch/
    └── lidar_slam.launch.py            # 雷达-only SLAM 专用启动
```

---

### 8.3 可选：静态 TF 发布（当雷达驱动无 laser→base_link TF 时）

大多数雷达驱动只发布 `/scan`，但不提供 `laser_frame -> base_link` 的 TF。  
启动时加 `publish_static_tf:=true` 即可自动补充该变换：

```bash
ros2 launch zone_localization lidar_slam.launch.py \
  slam_mode:=mapping \
  publish_static_tf:=true \
  laser_frame:=laser \
  base_frame:=base_link \
  tf_x:=0.0 tf_y:=0.0 tf_z:=0.1 \
  tf_roll:=0.0 tf_pitch:=0.0 tf_yaw:=0.0
```

| 参数 | 含义 | 默认值 |
|------|------|--------|
| `laser_frame` | `/scan` 的 `header.frame_id` | `laser` |
| `base_frame` | 底盘/载体坐标系 | `base_link` |
| `tf_x/y/z` | 雷达相对底盘平移（米） | `0.0/0.0/0.1` |
| `tf_roll/pitch/yaw` | 雷达相对底盘旋转（弧度） | `0.0/0.0/0.0` |

---

### 8.4 推车/手持建议

- **推荐**：将雷达 + 笔记本固定在购物小车或行李拉杆车上，安装高度 0.25 ~ 0.6 m。
- **路线**：先原地缓慢旋转 360°，再沿墙壁/走廊绕一个闭环回到起点。
- **速度**：步行速度（< 0.5 m/s），遇到长直走廊做轻微 S 形避免退化。
- **手持**：可临时验证 `/scan` 正常，但不推荐用于建图（抖动大）。

---

### 8.5 三组可复制命令

#### ① 在线建图（mapping）

```bash
# 终端 1：启动雷达驱动（示例，按实际驱动替换）
# ros2 launch ydlidar_ros2_driver ydlidar_launch.py

# 终端 2：启动 SLAM 建图
ros2 launch zone_localization lidar_slam.launch.py \
  slam_mode:=mapping \
  publish_static_tf:=true \
  laser_frame:=laser \
  base_frame:=base_link

# 终端 3（可选）：可视化
rviz2

# 建图完成后保存地图
ros2 run nav2_map_server map_saver_cli -f ~/mymap
# 同时保存 slam_toolbox posegraph（用于后续定位模式）
ros2 service call /slam_toolbox/serialize_map \
  slam_toolbox/srv/SerializePoseGraph "{filename: '/home/$(whoami)/mymap'}"
```

验证：

```bash
ros2 topic echo /scan --once              # 确认雷达数据
ros2 run tf2_ros tf2_echo map base_link   # 确认 tf 连续
ros2 topic echo /current_zone             # 若启动了 zone_manager
```

---

#### ② 基于已有地图的纯定位（localization）

```bash
# 终端 1：启动雷达驱动

# 终端 2：启动 SLAM 定位（使用之前保存的 posegraph，不含扩展名）
ros2 launch zone_localization lidar_slam.launch.py \
  slam_mode:=localization \
  map_file_name:=/home/$(whoami)/mymap \
  publish_static_tf:=true \
  laser_frame:=laser \
  base_frame:=base_link \
  enable_zone_manager:=true \
  side:=red
```

验证：

```bash
ros2 run tf2_ros tf2_echo map base_link   # 定位输出 TF
ros2 topic echo /current_zone             # 区域判定输出
```

---

#### ③ rosbag 录制与回放

```bash
# 录制（推车建图时同步录）
ros2 bag record /scan /tf /tf_static -o bag_lidar_test

# 查看内容
ros2 bag info bag_lidar_test

# 回放（可重复调参，--rate 1.0 正常速度）
ros2 bag play bag_lidar_test --rate 1.0

# 回放时同步启动建图（另开终端）
ros2 launch zone_localization lidar_slam.launch.py \
  slam_mode:=mapping \
  publish_static_tf:=true \
  laser_frame:=laser \
  base_frame:=base_link
```

---

### 8.6 与现有节点的集成

`lidar_slam.launch.py` 与 `zone_system.launch.py` 相互独立，可任意组合：

| 场景 | 推荐命令 |
|------|---------|
| 只建图，不接区域判定 | `lidar_slam.launch.py slam_mode:=mapping` |
| 建图 + 区域判定 | `lidar_slam.launch.py slam_mode:=mapping enable_zone_manager:=true` |
| 定位 + 区域判定 + 串口下发 | 先启动 `lidar_slam.launch.py slam_mode:=localization`，再启动 `zone_system.launch.py use_tf:=true use_pose_simulator:=false` |

slam_toolbox 输出的 TF 路径为 `map -> odom -> base_link`，  
`zone_manager_node` 设 `use_tf:=true`、`global_frame:=map`、`base_frame:=base_link` 即可无缝接入。

---

### 8.7 常见问题（SLAM 相关）

#### Q: `Lookup would require extrapolation into the future`
- TF 时戳不同步，检查雷达驱动时钟或调大 `tf_buffer_duration`。

#### Q: 地图扭曲、定位漂移
- 无里程计时纯 scan-to-scan 对特征少的环境（空旷大厅、纯直走廊）较敏感。
- 增加闭环：建图时走闭合路线回到起点。
- 调小 `minimum_travel_distance`（0.1 ~ 0.2 m）增加关键帧密度。

#### Q: `slam_toolbox: package not found`
- 按 §8.1 安装 `slam_toolbox` 后重新 `source /opt/ros/$ROS_DISTRO/setup.bash`。

#### Q: 启动后 `/scan` 没有数据
- 确认雷达驱动已启动，`ros2 topic hz /scan` 应显示 ≥ 5 Hz。
- 检查 USB 权限：`sudo chmod 666 /dev/ttyUSB0`（按实际设备号替换）。