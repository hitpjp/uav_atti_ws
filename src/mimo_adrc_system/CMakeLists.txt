cmake_minimum_required(VERSION 3.8)
project(mimo_adrc_system)

set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(include ${Eigen3_INCLUDE_DIRS})

# 核心算法源文件 (扁平化路径)
set(ADRC_LIB_SRCS
  src/AttitudeESO.cpp
  src/TargetTracker.cpp
  src/AttitudeController.cpp
  src/DisturbanceModel.cpp
)

# 1. 编译物理引擎节点
add_executable(uav_19dim_simulator 
  src/uav_simulator_node.cpp
  src/DisturbanceModel.cpp
)
# 核心修复：为模拟器添加 Eigen3 链接
target_link_libraries(uav_19dim_simulator Eigen3::Eigen)
ament_target_dependencies(uav_19dim_simulator rclcpp nav_msgs geometry_msgs std_msgs)

# 2. 编译高精度控制器节点
add_executable(high_precision_adrc_node 
  src/HighPrecisionAdrcNode.cpp
  ${ADRC_LIB_SRCS}
)
# 确保控制器也正确链接 Eigen3
target_link_libraries(high_precision_adrc_node Eigen3::Eigen)
ament_target_dependencies(high_precision_adrc_node rclcpp nav_msgs geometry_msgs std_msgs)
install(TARGETS uav_19dim_simulator high_precision_adrc_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
ament_package()