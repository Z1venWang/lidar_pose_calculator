cmake_minimum_required(VERSION 3.0.2)
project(lidar_pose_calculator)

## 设置C++标准
add_compile_options(-std=c++14)

## 查找依赖包
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
  pcl_ros
)

find_package(PCL REQUIRED)

## 声明catkin包
catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS 
    roscpp 
    std_msgs 
    sensor_msgs 
    geometry_msgs 
    tf2
    tf2_ros
    tf2_geometry_msgs
    pcl_conversions
    pcl_ros
  DEPENDS 
    PCL
)

## 包含目录
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  /usr/include/eigen3
)

## 链接目录
link_directories(${PCL_LIBRARY_DIRS})

## 添加PCL定义
add_definitions(${PCL_DEFINITIONS})

## 创建可执行文件
add_executable(lidar_pose_height_calculator 
  src/main.cpp
  src/LidarPoseHeightCalculator.cpp
)

## 链接库
target_link_libraries(lidar_pose_height_calculator
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
)

## 安装规则
install(TARGETS lidar_pose_height_calculator
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  FILES_MATCHING PATTERN "*.launch"
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
  FILES_MATCHING PATTERN "*.yaml" PATTERN "*.rviz"
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)
