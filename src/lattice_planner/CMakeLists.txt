cmake_minimum_required(VERSION 3.8)
project(lattice_planner)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(lidar_object_tracker REQUIRED)

add_executable(lattice_planner_node src/lattice_planner_node.cpp)
ament_target_dependencies(lattice_planner_node
  rclcpp
  nav_msgs
  geometry_msgs
  vision_msgs
  visualization_msgs
  lidar_object_tracker)

target_include_directories(lattice_planner_node PRIVATE
  include
  ${EIGEN3_INCLUDE_DIRS})

install(TARGETS lattice_planner_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME})

ament_package()
