cmake_minimum_required(VERSION 3.18)
project(kalman_filter)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED True)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CURRENT_ROS2_WORKSPACE_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(DEPENDENCY_BUILDS_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/deps")

#finding packages========================================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rosidl_default_generators REQUIRED)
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
#===========================================================================================
#adding our main executable=================================================================
add_executable(main_node src/Main.cpp)
ament_target_dependencies(main_node rclcpp)
#==============================================================================================
#adding libraries==============================================================================

#Kalman_Filter
add_subdirectory("${CURRENT_ROS2_WORKSPACE_DIRECTORY}/ros2_libraries/math" "${DEPENDENCY_BUILDS_DIRECTORY}/Math")
add_subdirectory("${CURRENT_ROS2_WORKSPACE_DIRECTORY}/ros2_libraries/extended_kalman_filter" "${DEPENDENCY_BUILDS_DIRECTORY}/extended_kalman_filter")

#linking the needed created libraries
target_link_libraries(main_node extended_kalman_filter)

#installing our executable so we can run it as a node from our terminal
install(TARGETS main_node DESTINATION lib/${PROJECT_NAME})

#finally ammenting the package
ament_package()
