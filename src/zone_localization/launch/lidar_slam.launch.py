"""
lidar_slam.launch.py
====================
雷达-only SLAM 专用启动文件（无机器人/无里程计）。

支持两种 slam_mode：
  mapping      —— 在线异步建图，同时输出 tf: map->odom->base_link
  localization —— 基于已有 posegraph 的纯定位（需传入 map_file_name）

并可选启动静态 TF 发布（当雷达驱动只发布 /scan 而没有 laser->base_link TF 时使用）。

用法示例（在线建图）：
  ros2 launch zone_localization lidar_slam.launch.py slam_mode:=mapping

用法示例（纯定位）：
  ros2 launch zone_localization lidar_slam.launch.py \\
      slam_mode:=localization \\
      map_file_name:=/absolute/path/to/mymap

用法示例（同时启动静态 TF + zone 判定）：
  ros2 launch zone_localization lidar_slam.launch.py \\
      slam_mode:=mapping \\
      publish_static_tf:=true \\
      laser_frame:=laser \\
      base_frame:=base_link \\
      enable_zone_manager:=true \\
      side:=red
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = get_package_share_directory("zone_localization")

    # ── 参数声明 ──────────────────────────────────────────────────────────

    # SLAM 模式：mapping | localization
    slam_mode_arg = DeclareLaunchArgument(
        "slam_mode",
        default_value="mapping",
        description="slam_toolbox 工作模式：mapping（在线建图）或 localization（基于已有地图定位）",
    )

    # 定位模式下的地图文件路径（posegraph，不含扩展名）
    map_file_name_arg = DeclareLaunchArgument(
        "map_file_name",
        default_value="",
        description="[localization 模式] slam_toolbox posegraph 文件路径（不含扩展名），"
        "如 /path/to/mymap",
    )

    # 是否发布静态 TF（laser_frame -> base_frame）
    publish_static_tf_arg = DeclareLaunchArgument(
        "publish_static_tf",
        default_value="false",
        description="是否发布静态 TF（laser_frame->base_frame）。"
        "当雷达驱动不提供该 TF 时设为 true",
    )

    # 静态 TF 参数
    laser_frame_arg = DeclareLaunchArgument(
        "laser_frame",
        default_value="laser",
        description="雷达坐标系名称（与 /scan 的 header.frame_id 一致）",
    )
    base_frame_arg = DeclareLaunchArgument(
        "base_frame",
        default_value="base_link",
        description="底盘坐标系名称",
    )
    tf_x_arg = DeclareLaunchArgument(
        "tf_x", default_value="0.0", description="雷达相对底盘的 x 偏移（米）"
    )
    tf_y_arg = DeclareLaunchArgument(
        "tf_y", default_value="0.0", description="雷达相对底盘的 y 偏移（米）"
    )
    tf_z_arg = DeclareLaunchArgument(
        "tf_z", default_value="0.1", description="雷达相对底盘的 z 偏移（米）"
    )
    tf_roll_arg = DeclareLaunchArgument(
        "tf_roll", default_value="0.0", description="雷达相对底盘的 roll（弧度）"
    )
    tf_pitch_arg = DeclareLaunchArgument(
        "tf_pitch", default_value="0.0", description="雷达相对底盘的 pitch（弧度）"
    )
    tf_yaw_arg = DeclareLaunchArgument(
        "tf_yaw", default_value="0.0", description="雷达相对底盘的 yaw（弧度）"
    )

    # 是否同步启动 zone_manager_node（需要 /scan 可用 + slam 已出 tf）
    enable_zone_manager_arg = DeclareLaunchArgument(
        "enable_zone_manager",
        default_value="false",
        description="是否同时启动 zone_manager_node（依赖 slam 输出的 map->base_link TF）",
    )

    # 场地颜色（zone_manager 用）
    side_arg = DeclareLaunchArgument(
        "side",
        default_value="red",
        description="场地颜色：red 或 blue（zone_manager 参数选择）",
    )

    # ── 便捷变量 ──────────────────────────────────────────────────────────
    slam_mode = LaunchConfiguration("slam_mode")
    base_frame = LaunchConfiguration("base_frame")

    # ── 选择 slam_toolbox 配置文件（按 slam_mode） ────────────────────────
    mapping_yaml = os.path.join(pkg, "config", "slam_toolbox_mapping.yaml")
    localization_yaml = os.path.join(pkg, "config", "slam_toolbox_localization.yaml")

    slam_params_file = PythonExpression(
        ['"', mapping_yaml, '" if "', slam_mode, '" == "mapping" else "', localization_yaml, '"']
    )

    # ── slam_toolbox 节点（mapping 模式） ─────────────────────────────────
    # 使用 online_async 模式：扫描频率低或无 odom 时最稳定
    slam_toolbox_mapping = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        condition=IfCondition(PythonExpression(['"', slam_mode, '" == "mapping"'])),
        parameters=[
            slam_params_file,
            {"base_frame": base_frame},
        ],
    )

    # ── slam_toolbox 节点（localization 模式） ────────────────────────────
    slam_toolbox_localization = Node(
        package="slam_toolbox",
        executable="localization_slam_toolbox_node",
        name="slam_toolbox",
        output="screen",
        condition=IfCondition(PythonExpression(['"', slam_mode, '" == "localization"'])),
        parameters=[
            slam_params_file,
            {
                "base_frame": base_frame,
                "map_file_name": LaunchConfiguration("map_file_name"),
            },
        ],
    )

    # ── 静态 TF：base_frame -> laser_frame ───────────────────────────────
    # 使用具名参数避免 ROS 2 各版本间位置参数顺序差异
    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="static_tf_laser_to_base",
        output="screen",
        condition=IfCondition(LaunchConfiguration("publish_static_tf")),
        arguments=[
            "--x", LaunchConfiguration("tf_x"),
            "--y", LaunchConfiguration("tf_y"),
            "--z", LaunchConfiguration("tf_z"),
            "--yaw", LaunchConfiguration("tf_yaw"),
            "--pitch", LaunchConfiguration("tf_pitch"),
            "--roll", LaunchConfiguration("tf_roll"),
            "--frame-id", LaunchConfiguration("base_frame"),   # parent
            "--child-frame-id", LaunchConfiguration("laser_frame"),  # child
        ],
    )

    # ── zone_manager_node（可选，use_tf=true 模式） ────────────────────────
    zones_red = os.path.join(pkg, "config", "zones_red.yaml")
    zones_blue = os.path.join(pkg, "config", "zones_blue.yaml")
    params_red = os.path.join(pkg, "config", "zone_manager_red.params.yaml")
    params_blue = os.path.join(pkg, "config", "zone_manager_blue.params.yaml")
    side = LaunchConfiguration("side")

    zones_file_expr = PythonExpression(
        ['"', zones_red, '" if "', side, '" == "red" else "', zones_blue, '"']
    )
    zone_params_expr = PythonExpression(
        ['"', params_red, '" if "', side, '" == "red" else "', params_blue, '"']
    )

    zone_manager = Node(
        package="zone_localization",
        executable="zone_manager_node",
        name="zone_manager_node",
        output="screen",
        condition=IfCondition(LaunchConfiguration("enable_zone_manager")),
        parameters=[
            zone_params_expr,
            {
                "zones_file": zones_file_expr,
                "use_tf": True,           # slam 输出 TF，直接使用
                "global_frame": "map",
                "base_frame": base_frame,
            },
        ],
    )

    return LaunchDescription(
        [
            # 参数
            slam_mode_arg,
            map_file_name_arg,
            publish_static_tf_arg,
            laser_frame_arg,
            base_frame_arg,
            tf_x_arg,
            tf_y_arg,
            tf_z_arg,
            tf_roll_arg,
            tf_pitch_arg,
            tf_yaw_arg,
            enable_zone_manager_arg,
            side_arg,
            # 节点
            static_tf_node,
            slam_toolbox_mapping,
            slam_toolbox_localization,
            zone_manager,
        ]
    )
