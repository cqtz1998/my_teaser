cmake_minimum_required(VERSION 3.0.2)
project(my_teaser_ros)

# ========== C++ 标准 ==========
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ========== 查找依赖 ==========
find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
  visualization_msgs
  tf2
  tf2_ros
  pcl_ros
  pcl_conversions
  message_generation
)

# PCL (>= 1.8)
find_package(PCL 1.8 REQUIRED COMPONENTS common io features kdtree search)

# Eigen3
find_package(Eigen3 REQUIRED)

# FLANN (通常随 PCL 安装)
find_package(Flann REQUIRED)

# OpenMP
find_package(OpenMP)

# ========== 服务定义 ==========
add_service_files(
  FILES
  TriggerRegistration.srv
)

generate_messages(
  DEPENDENCIES
  std_msgs
  geometry_msgs
)

# ========== catkin 包导出 ==========
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}_core
  CATKIN_DEPENDS
    roscpp
    sensor_msgs
    geometry_msgs
    visualization_msgs
    tf2
    tf2_ros
    pcl_ros
    pcl_conversions
    message_runtime
)

# ========== 头文件路径 ==========
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${FLANN_INCLUDE_DIRS}
)

# ========== 核心算法库（无 ROS 依赖）==========
add_library(${PROJECT_NAME}_core
  src/fpfh.cc
  src/matcher.cc
  src/graph.cc
  src/registration.cc
)

target_link_libraries(${PROJECT_NAME}_core
  ${PCL_LIBRARIES}
  ${FLANN_LIBRARIES}
)

if(OpenMP_CXX_FOUND)
  target_link_libraries(${PROJECT_NAME}_core OpenMP::OpenMP_CXX)
endif()

# 使核心库可见（因为头文件中有 Eigen 对齐类型）
target_compile_definitions(${PROJECT_NAME}_core PRIVATE EIGEN_DONT_VECTORIZE)
target_compile_definitions(${PROJECT_NAME}_core PRIVATE EIGEN_DONT_ALIGN)

# ========== ROS 节点可执行文件 ==========
add_executable(teaser_ros_node
  src/teaser_ros.cpp
)

add_dependencies(teaser_ros_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(teaser_ros_node
  ${PROJECT_NAME}_core
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

# ========== 安装 ==========
install(TARGETS ${PROJECT_NAME}_core teaser_ros_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
