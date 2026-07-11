# hunter_ws — Turtle Hunter (Python)

The Python implementation of the [Turtle Hunter](../README.md): a hunter turtle that chases and catches the nearest of a field of target turtles on ROS 2 `turtlesim`.

- **Build type:** `ament_python`
- **ROS 2 distro:** Jazzy
- **Runnable package:** `tracker_pkg`

## Layout

```
src/
├── tracker_pkg/                      # the ROS 2 package
│   └── tracker_pkg/
│       ├── geometry/
│       │   ├── core/                 # pure math: Vec2, Pose2D, control law, kinematics, targets
│       │   ├── world.py             # the World domain model (name → Pose2D + hunt logic)
│       │   ├── config.py            # validated, YAML-loadable Config
│       │   └── ports.py             # TurtleIO protocol (the backend interface)
│       ├── hunter.py                # Hunter — the orchestrator
│       ├── ros/
│       │   ├── main.py              # `hunter` entry point (real turtlesim)
│       │   └── turtle_io.py         # RosTurtleIO — the only ROS-aware code
│       └── sim/
│           ├── sim_turtle_io.py     # offline async fake turtlesim (implements TurtleIO)
│           └── demo.py              # run the whole hunt with no ROS
└── turtle_tracker/                   # earlier prototype of the same design (see below)
```

### `tracker_pkg` vs. `turtle_tracker`

`tracker_pkg` is the packaged ROS 2 node — the thing you build and run. `turtle_tracker` is an **earlier, pre-packaging prototype** of the same architecture, kept for reference: it has its own `spoof/` fake turtlesim, a duck-typed message adapter (`adapter.py` / `messages.py`), and a matplotlib visualizer (`viz.py`). If you just want to run the hunter, use `tracker_pkg`.

## Design in one paragraph

The hunt logic (`Hunter`, `World`, the control law) speaks only in plain value types — `Pose2D`, `Command`, `Vec2` — and reaches the outside world through the `TurtleIO` protocol (`geometry/ports.py`). Two backends implement it: `RosTurtleIO` (publishes `Twist`, subscribes to `/pose`, calls `/spawn` and `/kill`) and `SimTurtleIO` (an in-process async stand-in that integrates poses with the same kinematics turtlesim uses). Nothing above the port knows which one it's talking to, so the same code runs on real turtlesim and offline. `Config` validates tuning values and assembles a `World`; `core/` has no dependencies at all.

## Run it

### Against real turtlesim

```bash
cd hunter_ws
colcon build
source install/setup.bash

# terminal 1
ros2 run turtlesim turtlesim_node

# terminal 2
ros2 run tracker_pkg hunter
```

`turtle1` (the hunter) spawns 6 random targets and chases them down one by one, catching (killing) each on contact.

### Offline, no ROS

The whole hunt runs in-process against the fake turtlesim — handy for iterating on the control law:

```bash
# from src/tracker_pkg, with the package importable
python -m tracker_pkg.sim.demo
python -m tracker_pkg.sim.demo -n 8 --seed 3
```

### Watch it (prototype visualizer)

The `turtle_tracker` prototype includes a matplotlib animation of a `World` running to completion:

```bash
python -m turtle_tracker.viz                    # interactive
python -m turtle_tracker.viz --save hunt.gif    # render to a gif
```

## Configuration

Tuning values live in `Config` (`geometry/config.py`) and can be loaded/validated from YAML via `Config.from_yaml(path)`. Notable knobs:

| Field | Meaning | Default |
|-------|---------|---------|
| `control.k_linear` / `k_angular` | proportional gains (speed / turn) | 1.0 / 4.0 |
| `control.max_linear` / `max_angular` | speed / yaw-rate caps | 2.0 / 6.0 |
| `control.slowdown_radius` | ease-in distance so it arrives instead of overshooting | 1.5 |
| `collision_radius` | catch distance | 0.5 |
| `bounds` | spawn range inside the arena | (0.5, 10.5) |
| `min_separation` | min spacing between spawns (0 = off) | 0.0 |
| `dt` | control/sim timestep (s) | 0.05 |

Invalid values (negative gains, zero timestep, out-of-arena bounds, unknown keys) are rejected at load time.

## Tests

```bash
# ROS package tests (via colcon)
colcon test --packages-select tracker_pkg
colcon test-result --verbose

# or the pure-core tests directly
pytest src/tracker_pkg/tracker_pkg/geometry/core/tests
```

## Requirements

- ROS 2 Jazzy with `turtlesim`, `rclpy`, `geometry_msgs`
- Python 3 with `PyYAML`
- `matplotlib` for the optional visualizer

## License

[MIT](../LICENSE) (declared in `package.xml` and `setup.py`).
