from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch.conditions import IfCondition, UnlessCondition
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg = get_package_share_directory('zone_localization')

    zones_red = os.path.join(pkg, 'config', 'zones_red.yaml')
    zones_blue = os.path.join(pkg, 'config', 'zones_blue.yaml')
    params_red = os.path.join(pkg, 'config', 'zone_manager_red.params.yaml')
    params_blue = os.path.join(pkg, 'config', 'zone_manager_blue.params.yaml')

    mcu_yaml = os.path.join(pkg, 'config', 'mcu_bridge.yaml')
    loc_yaml = os.path.join(pkg, 'config', 'lidar_localizer.yaml')
    sim_yaml = os.path.join(pkg, 'config', 'pose_simulator.yaml')

    side_arg = DeclareLaunchArgument('side', default_value='red')
    use_tf_arg = DeclareLaunchArgument('use_tf', default_value='false')
    global_frame_arg = DeclareLaunchArgument('global_frame', default_value='map')
    base_frame_arg = DeclareLaunchArgument('base_frame', default_value='base_link')
    use_pose_simulator_arg = DeclareLaunchArgument('use_pose_simulator', default_value='true')
    enable_mcu_bridge_arg = DeclareLaunchArgument('enable_mcu_bridge', default_value='true')
    serial_port_arg = DeclareLaunchArgument('serial_port', default_value='/dev/ttyUSB0')
    map_yaml_arg = DeclareLaunchArgument('map_yaml', default_value='')

    side = LaunchConfiguration('side')

    zones_file_expr = PythonExpression([
        '"', zones_red, '" if "', side, '" == "red" else "', zones_blue, '"'
    ])
    zone_params_expr = PythonExpression([
        '"', params_red, '" if "', side, '" == "red" else "', params_blue, '"'
    ])

    pose_simulator = Node(
        package='zone_localization',
        executable='pose_simulator_node',
        name='pose_simulator_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('use_pose_simulator')),
        parameters=[sim_yaml]
    )

    lidar_localizer = Node(
        package='zone_localization',
        executable='lidar_localizer_node',
        name='lidar_localizer_node',
        output='screen',
        condition=UnlessCondition(LaunchConfiguration('use_pose_simulator')),
        parameters=[
            loc_yaml,
            {
                'map_yaml': LaunchConfiguration('map_yaml'),
                'base_frame': LaunchConfiguration('base_frame'),
                'map_frame': LaunchConfiguration('global_frame'),
            }
        ]
    )

    zone_manager = Node(
        package='zone_localization',
        executable='zone_manager_node',
        name='zone_manager_node',
        output='screen',
        parameters=[
            zone_params_expr,
            {
                'zones_file': zones_file_expr,
                'use_tf': LaunchConfiguration('use_tf'),
                'global_frame': LaunchConfiguration('global_frame'),
                'base_frame': LaunchConfiguration('base_frame'),
            }
        ]
    )

    behavior_router = Node(
        package='zone_localization',
        executable='behavior_router_node',
        name='behavior_router_node',
        output='screen'
    )

    mcu_bridge = Node(
        package='zone_localization',
        executable='mcu_bridge_node',
        name='mcu_bridge_node',
        output='screen',
        condition=IfCondition(LaunchConfiguration('enable_mcu_bridge')),
        parameters=[mcu_yaml, {'serial_port': LaunchConfiguration('serial_port')}]
    )

    return LaunchDescription([
        side_arg,
        use_tf_arg,
        global_frame_arg,
        base_frame_arg,
        use_pose_simulator_arg,
        enable_mcu_bridge_arg,
        serial_port_arg,
        map_yaml_arg,
        pose_simulator,
        lidar_localizer,
        zone_manager,
        behavior_router,
        mcu_bridge
    ])