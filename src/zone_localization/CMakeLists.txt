cmake_minimum_required(VERSION 3.8)
project(zone_localization)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(include)

add_executable(zone_manager_node src/zone_manager_node.cpp)
ament_target_dependencies(zone_manager_node
  rclcpp std_msgs geometry_msgs tf2 tf2_ros
)
target_link_libraries(zone_manager_node yaml-cpp)

add_executable(behavior_router_node src/behavior_router_node.cpp)
ament_target_dependencies(behavior_router_node
  rclcpp std_msgs
)

add_executable(mcu_bridge_node src/mcu_bridge_node.cpp)
ament_target_dependencies(mcu_bridge_node
  rclcpp std_msgs
)

add_executable(lidar_localizer_node src/lidar_localizer_node.cpp)
ament_target_dependencies(lidar_localizer_node
  rclcpp sensor_msgs geometry_msgs tf2_ros
)
target_link_libraries(lidar_localizer_node yaml-cpp)

add_executable(pose_simulator_node src/pose_simulator_node.cpp)
ament_target_dependencies(pose_simulator_node
  rclcpp geometry_msgs
)
target_link_libraries(pose_simulator_node ${OpenCV_LIBS})

install(TARGETS
  zone_manager_node
  behavior_router_node
  mcu_bridge_node
  lidar_localizer_node
  pose_simulator_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()