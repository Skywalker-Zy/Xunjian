cmake_minimum_required(VERSION 3.16)
project(a2_robot_control LANGUAGES CXX)

set(BUILD_EXAMPLES OFF CACHE BOOL "Build all Unitree SDK examples" FORCE)
add_subdirectory("${CMAKE_CURRENT_SOURCE_DIR}/../unitree_sdk2" sdk)

add_subdirectory(src/key_control_demo)
add_subdirectory(src/status_demo)
add_subdirectory(src/slam_position_demo)
add_subdirectory(src/waypoint_route_demo)
