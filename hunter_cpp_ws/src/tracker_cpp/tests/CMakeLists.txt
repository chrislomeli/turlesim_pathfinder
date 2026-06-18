# Core GoogleTest suite, built only under `colcon test` (BUILD_TESTING).
#
# Uses ament_cmake_gtest instead of FetchContent: it links the GoogleTest that
# ships with ROS2, gives us a ready-made main(), and registers the executable
# with CTest so `colcon test` runs it. No network / vendored gtest needed.
#
# Add each new *_test.cpp here as you port more modules.
find_package(ament_cmake_gtest REQUIRED)

ament_add_gtest(core_tests
    vec2_test.cpp
    angles_test.cpp
    pose2d_test.cpp
    targets_test.cpp
    kinematics_test.cpp
    control_test.cpp
    world_test.cpp
)

# Link the core under test. tracker_lib's PUBLIC include path (src/) flows
# through, so the test files can #include "geometry/vec2.hpp" etc.
target_link_libraries(core_tests tracker_lib)
