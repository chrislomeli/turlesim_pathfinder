# hunter_cpp_ws — Turtle Hunter (C++)

The C++23 port of the [Turtle Hunter](../README.md): a hunter turtle that chases and catches the nearest of a field of target turtles on ROS 2 `turtlesim`. It's a deliberate port of the [Python implementation](../hunter_ws/) — same architecture, same control law — several headers cite their Python counterpart as the spec.

- **Build type:** `ament_cmake`
- **ROS 2 distro:** Jazzy (needs a **C++23** toolchain — gcc 13+)
- **Runnable package:** `tracker_cpp`

## Layout

The package keeps a single source of truth — a pure core library, one ROS boundary, and tests:

```
src/tracker_cpp/
├── src/                     # tracker_lib — the pure, ROS-free core library
│   ├── geometry/            #   Vec2, Pose2D, angles, kinematics, targets, interval
│   ├── control/             #   the control law (Controller + params)
│   ├── hunt/                #   World (domain model) + TurtleIO port (ports.hpp)
│   ├── app/                 #   Config (validation) + Hunter (composition root)
│   └── CMakeLists.txt       #   builds tracker_lib
├── ros/                     # the ONLY ROS-aware code
│   ├── main.cpp             #   `hunter` entry point
│   └── ros_turtle_io.{hpp,cpp}  # RosTurtleIO — Twist/Pose ↔ core values
├── tests/                   # GoogleTest cases for the core (run via colcon test)
├── CMakeLists.txt
└── package.xml
```

`colcon`/`ament` drives everything from the top-level `CMakeLists.txt`; the core is built as a normal `add_library` target that the node and the tests link against. There is no separate plain-CMake build.

## Design

Same shape as the Python version: the hunt logic (`Hunter`, `hunt::World`, the control law) speaks only in core value types (`Pose2D`, `Command`, `Vec2`) and reaches the world through the `TurtleIO` port (`hunt/ports.hpp`). `RosTurtleIO` is the single ROS-aware implementation, converting `Twist`/`Pose` at the wire; nothing above it sees a ROS message. The pure core (`tracker_lib`) has no ROS dependency, so it builds and tests standalone.

A couple of C++-specific decisions worth knowing, both documented at their definitions:

- **`std::map` for the turtle table** — deterministic iteration, unlike Python's insertion-ordered `dict`. This diverges from Python only once auto-naming passes `target9 → target10`; it's a deliberate difference.
- **`Hunter` is non-movable** — `main.cpp` declares the node before the hunter so the hunter is destroyed first; its pose-subscription callback captures `this`, so ordering guarantees the callback can never fire at a dangling `Hunter`. The lifetime reasoning is spelled out at the top of `main.cpp`.

## Build & run

```bash
cd hunter_cpp_ws
colcon build
source install/setup.bash

# terminal 1
ros2 run turtlesim turtlesim_node

# terminal 2
ros2 run tracker_cpp hunter
```

`turtle1` (the hunter) spawns 6 random targets and chases them down, catching (killing) each on contact.

> **Toolchain note:** the core uses C++23 (`std::format`, ranges, `std::numbers`). This needs gcc 13+ / a recent distro like Jazzy. On Humble (gcc 11) `std::format` is unavailable and the core won't compile as-is.

## Tests

Core logic is covered by GoogleTest, built only under `colcon test` (via ament's GoogleTest wrapper — no network/FetchContent):

```bash
colcon test --packages-select tracker_cpp
colcon test-result --verbose
```

Cases cover `vec2`, `pose2d`, `angles`, `kinematics`, `targets`, `control`, and `world`.

## Requirements

- ROS 2 Jazzy with `turtlesim`, `rclcpp`, `geometry_msgs`
- A C++23 compiler (gcc 13+)
- `ament_cmake_gtest` for the tests

## License

MIT (declared in `package.xml`).
