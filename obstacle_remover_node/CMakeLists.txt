cmake_minimum_required(VERSION 3.8)
project(unitree_pointcloud_filter)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Znajdź wymagane pakiety ROS 2 oraz biblioteki
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)

# Osobny węzeł obstacle_remover_node. Logic Node zadania 2 steruje nim tylko parametrami, więc nic
# stąd nie jest linkowane przez inne pakiety. Nie wymaga MoveIt: da się go zbudować na komputerze robota.
add_executable(obstacle_remover_node
  src/obstacle_remover_node.cpp
  src/obstacle_remover_node_main.cpp
)

target_compile_features(obstacle_remover_node PRIVATE cxx_std_17)

target_include_directories(obstacle_remover_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${PCL_INCLUDE_DIRS}
)

ament_target_dependencies(obstacle_remover_node
  rclcpp
  rcl_interfaces
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  pcl_conversions
)

target_link_libraries(obstacle_remover_node ${PCL_LIBRARIES})

install(
  TARGETS obstacle_remover_node
  DESTINATION lib/${PROJECT_NAME}
)

# Launch i parametry (uruchamia je też g1_moveit/launch/move_group(_real).launch.py z octomap:=true)
install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
