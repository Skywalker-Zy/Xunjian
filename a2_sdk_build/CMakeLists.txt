cmake_minimum_required(VERSION 3.16)
project(a2_examples LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
# Configure only the A2 examples. The H2X example needs a newer yaml-cpp target.
set(BUILD_EXAMPLES OFF CACHE BOOL "Build all Unitree SDK examples" FORCE)

set(UNITREE_SDK_SOURCE "${CMAKE_CURRENT_LIST_DIR}/../unitree_sdk2")
add_subdirectory("${UNITREE_SDK_SOURCE}" sdk)
add_subdirectory("${UNITREE_SDK_SOURCE}/example/a2" a2)
