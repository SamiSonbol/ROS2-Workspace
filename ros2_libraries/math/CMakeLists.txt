cmake_minimum_required(VERSION 3.18)
include("${CMAKE_CURRENT_SOURCE_DIR}/../helper_functions.cmake")

add_library_from_explicit_source_and_include_folder_paths(math "${CMAKE_CURRENT_SOURCE_DIR}/src" "${CMAKE_CURRENT_SOURCE_DIR}/include")