# Turtle Hunter

A small ROS 2 project built on [`turtlesim`](https://docs.ros.org/en/rolling/Tutorials/Beginner-CLI-Tools/Introducing-Turtlesim/Introducing-Turtlesim.html): a **hunter turtle** chases down a field of randomly-spawned **target turtles**, always going after the nearest one, and "catches" each target it reaches (removing it from the arena) until none are left.

It exists twice — once in **Python** and once in **C++23** — as two independent implementations of the same design. The point of the repo is less the game and more the *architecture*: a pure, ROS-free core that can be simulated and unit-tested offline, wrapped by a thin ROS boundary so the exact same hunt logic runs against real `turtlesim`.

```
┌───────────────────────────────────────────────────────────────┐
│  Hunter (orchestrator)                                         │
│    on each pose update →  World.plan()  →  drive / catch       │
└───────────────┬───────────────────────────────────────────────┘
                │ speaks only in core values (Pose2D, Command)
        ┌───────┴────────┐  TurtleIO port (interface)
        │                │
   ┌────┴─────┐    ┌─────┴──────┐
   │ RosTurtleIO│   │ Sim adapter │   ← two interchangeable backends
   │ (turtlesim)│   │ (offline)   │
   └────────────┘   └─────────────┘
```

## The idea

Everything above the `TurtleIO` boundary deals in plain value types — a `Pose2D`, a velocity `Command`, a `Vec2` — never a ROS `Twist` or message. That boundary has two implementations:

- **Real backend** (`RosTurtleIO`) — publishes `Twist` to `/turtleN/cmd_vel`, subscribes to `/turtleN/pose`, calls the `/spawn` and `/kill` services. The only ROS-aware code in the project.
- **Offline backend** (a fake turtlesim) — holds ground-truth poses and integrates them with the same kinematics turtlesim uses, so the whole hunt runs to completion in-process with no ROS installed.

Because the hunt logic only ever sees the port, the same `Hunter` / `World` / control law drives both. The offline path is what makes the core fast to test and easy to visualize.

### The pieces (same in both languages)

| Layer | Responsibility |
|-------|----------------|
| **geometry / core** | Pure spatial math: `Vec2`, `Pose2D`, angle wrapping, unicycle kinematics, nearest-target search. No dependencies. |
| **control** | The control law. turtlesim is a *unicycle* (drives along its heading, turns in place — no strafing), so the controller turns toward the target while easing forward speed by how well it's aimed and how close it is. |
| **World** | The domain model: a `name → Pose2D` map plus the hunt logic (`plan()` picks the nearest target and computes a command; `step()` advances one offline tick). Pure — no ROS. |
| **Config** | Validated, YAML-loadable tuning values (gains, caps, radii, bounds). The trust boundary between external input and the core. |
| **Hunter** | The orchestrator. Subscribes to the hunter's pose; on each update calls `World.plan()` and issues a drive command or a catch. |
| **TurtleIO** | The port (interface) the two backends implement. |

## Workspaces

This repo is two standalone [colcon](https://colcon.readthedocs.io/) workspaces, each documented in its own README:

- **[`hunter_ws/`](hunter_ws/)** — the Python implementation (`ament_python`, package `tracker_pkg`).
- **[`hunter_cpp_ws/`](hunter_cpp_ws/)** — the C++23 port (`ament_cmake`, package `tracker_cpp`).

The C++ side is a deliberate port of the Python design; several C++ headers cite their Python counterpart as the spec, and note where the languages forced a different shape (e.g. `std::map` vs. an insertion-ordered `dict`).

## Quick start

Both packages target **ROS 2 Jazzy** and were developed on Linux. See each workspace README for full instructions; the short version:

```bash
# Python
cd hunter_ws && colcon build && source install/setup.bash
ros2 run turtlesim turtlesim_node          # terminal 1
ros2 run tracker_pkg hunter                # terminal 2

# C++ (needs a C++23 toolchain — gcc 13+ / Jazzy)
cd hunter_cpp_ws && colcon build && source install/setup.bash
ros2 run turtlesim turtlesim_node          # terminal 1
ros2 run tracker_cpp hunter                # terminal 2
```

You can also run the hunt **without ROS at all** — see the Python workspace README for the offline demo and the matplotlib visualization.

## Status

This is a personal project, shared as-is to show the design. It is not published to a package index and not intended for production use. Contributions and issues are welcome, but there's no support commitment.

## License

[MIT](LICENSE) — both packages (`tracker_pkg` and `tracker_cpp`) declare it in their manifests.
