# ROS2 (ament_cmake) package: the C++ port of tracker_pkg, run on turtlesim.
#
# Layout after the reorg (single source of truth, no nested src trees):
#   src/    the pure, ROS-free core library (tracker_lib) + its CMakeLists.txt
#   ros/    the only ROS-aware code: the hunter node + RosTurtleIO backend
#   tests/  GoogleTest cases for the core, run via `colcon test`
#
# colcon/ament drives everything from this one file. There is no separate plain
# CMake build anymore; the core is built here as a normal add_library target,
# which ament_cmake (just CMake underneath) links into the node and the tests.

cmake_minimum_required(VERSION 3.20)
project(tracker_cpp)

# The core uses C++23 (std::format, ranges, std::numbers). Set it BEFORE
# add_subdirectory so the core compiles with it too.
# NOTE: needs a recent toolchain — gcc 13+ / a ROS2 distro like Jazzy. On Humble
# (gcc 11) std::format is unavailable and the core won't compile as-is.
set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- dependencies ------------------------------------------------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(turtlesim REQUIRED)

# --- core library ------------------------------------------------------------
# src/CMakeLists.txt defines `tracker_lib` and puts src/ on its PUBLIC include
# path, so #include "geometry/vec2.hpp", "hunt/world.hpp" etc. resolve.
add_subdirectory(src)

# --- hunter node -------------------------------------------------------------
# The ROS backend + entry point. main.cpp pulls in tracker::app::Hunter via
# tracker_lib; ros_turtle_io.cpp is the rclcpp boundary (Twist/Pose <-> core).
add_executable(hunter
  ros/main.cpp
  ros/ros_turtle_io.cpp
)
# tracker_lib already exposes src/ on its PUBLIC include path; this adds ros/ so
# main.cpp can #include "ros_turtle_io.hpp".
target_include_directories(hunter PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/ros)
target_link_libraries(hunter tracker_lib)
ament_target_dependencies(hunter rclcpp geometry_msgs turtlesim)

# Install to lib/<pkg> so `ros2 run tracker_cpp hunter` can find it.
install(TARGETS hunter DESTINATION lib/${PROJECT_NAME})

# --- tests -------------------------------------------------------------------
# Built only under `colcon test` (BUILD_TESTING). Uses ament's GoogleTest
# wrapper (system gtest) — no FetchContent / network needed.
if(BUILD_TESTING)
  add_subdirectory(tests)
endif()

ament_package()
