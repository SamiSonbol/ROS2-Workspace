cmake_minimum_required(VERSION 3.18)
include("${CMAKE_CURRENT_SOURCE_DIR}/../helper_functions.cmake")

set(rplidar_sdk_directory "${CMAKE_CURRENT_SOURCE_DIR}/rplidar_sdk")
set(rplidar_sdk_lib_file "${rplidar_sdk_directory}/output/Linux/Release/libsl_lidar_sdk.a")
set(rplidar_sdk_src_folder "${rplidar_sdk_directory}/sdk/src")
set(rplidar_sdk_include_folder "${rplidar_sdk_directory}/sdk/include")

add_imported_static_library_from_explicit_paths(rplidar_sdk "${rplidar_sdk_lib_file}" "${rplidar_sdk_src_folder}")
target_include_directories(rplidar_sdk INTERFACE "${rplidar_sdk_include_folder}")

add_library_from_explicit_source_and_include_folder_paths(RPLIDAR_C1 "${CMAKE_CURRENT_SOURCE_DIR}/src" "${CMAKE_CURRENT_SOURCE_DIR}/include")
target_link_libraries(RPLIDAR_C1 rplidar_sdk pthread)

ament_target_dependencies(
    RPLIDAR_C1 
    rclcpp
    geometry_msgs
    nav_msgs
    sensor_msgs
    tf2_ros
    tf2
    tf2_geometry_msgs
)