cmake_minimum_required(VERSION 3.18)
include("${CMAKE_CURRENT_SOURCE_DIR}/../helper_functions.cmake")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geographic_msgs REQUIRED)
find_package(geodesy REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(Eigen3 REQUIRED)

add_library_from_explicit_source_and_include_folder_paths(extended_kalman_filter "${CMAKE_CURRENT_SOURCE_DIR}/src" "${CMAKE_CURRENT_SOURCE_DIR}/include")
ament_target_dependencies(
  extended_kalman_filter 
  rclcpp
  rclcpp_components
  geometry_msgs
  nav_msgs
  sensor_msgs
  geographic_msgs
  geodesy
  tf2
  tf2_ros
  tf2_geometry_msgs
  message_filters
  Eigen3
)