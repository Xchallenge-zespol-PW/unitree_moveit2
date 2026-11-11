cmake_minimum_required(VERSION 3.8)
project(unitree_pointcloud_filter) # Dopasuj nazwę pakietu, jeśli jest inna

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Znajdź wymagane pakiety ROS 2 oraz biblioteki
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)

# Dodaj bibliotekę / węzeł ObstacleRemoverNode
add_library(obstacle_remover_lib SHARED
  src/obstacle_remover_node.cpp
)

ament_target_dependencies(obstacle_remover_lib
  rclcpp
  sensor_msgs
  pcl_conversions
)

target_link_libraries(obstacle_remover_lib ${PCL_LIBRARIES})
target_include_directories(obstacle_remover_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Jeśli chcesz, aby to był osobny wykonywalny węzeł ROS 2 (executable):
add_executable(obstacle_remover_node_exec
  src/obstacle_remover_node.cpp
  # Możesz tu dodać plik main.cpp, jeśli wydzielasz main osobno, 
  # lub zostawić, jeśli obstacle_remover_node.cpp ma własny int main()
)

ament_target_dependencies(obstacle_remover_node_exec
  rclcpp
  sensor_msgs
  pcl_conversions
)

target_link_libraries(obstacle_remover_node_exec ${PCL_LIBRARIES})

# Instalacja nagłówków, bibliotek i węzłów
install(
  DIRECTORY include/
  DESTINATION include
)

install(TARGETS
  obstacle_remover_lib
  obstacle_remover_node_exec
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()