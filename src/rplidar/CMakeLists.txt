cmake_minimum_required(VERSION 3.18)
project(rplidar)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED True)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(DEPENDENCY_BUILDS_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/deps")
set(CURRENT_ROS2_WORKSPACE_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../..")

include("${CURRENT_ROS2_WORKSPACE_DIRECTORY}/ros2_libraries/helper_functions.cmake")
#finding packages========================================================
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(Eigen3 REQUIRED)
#===========================================================================================
#adding our executables
add_executable(main_node src/Main.cpp)
ament_target_dependencies(
  main_node 
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
)

add_executable(secondary_node src/Main_Secondary.cpp)
ament_target_dependencies(
  secondary_node 
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
)
#==============================================================================================
#adding libraries==============================================================================

#RPLIDAR_C1
add_subdirectory("${CURRENT_ROS2_WORKSPACE_DIRECTORY}/ros2_libraries/RPLIDAR_C1" "${DEPENDENCY_BUILDS_DIRECTORY}/RPLIDAR_C1")

#drive
add_library_from_libraries_folder_in_current_directory(drive lib)
ament_target_dependencies(
  drive 
  rclcpp
  geometry_msgs
  sensor_msgs
)

#Reactive_Navigation
add_library_from_libraries_folder_in_current_directory(Reactive_Navigation lib)
ament_target_dependencies(
  Reactive_Navigation 
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  tf2
  tf2_geometry_msgs
)

#linking and installing
target_link_libraries(main_node drive RPLIDAR_C1)
install(TARGETS main_node DESTINATION lib/${PROJECT_NAME})

target_link_libraries(secondary_node Reactive_Navigation RPLIDAR_C1)
install(TARGETS secondary_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

#finally ammenting the package
ament_package()
