# Capstone Project — Turtle Hunter

The final project of the tutorial series. It replaces the original
*spawn → move in a circle → kill* exercise with a real one: a **hunter turtle**
that chases down a field of randomly-spawned targets on `turtlesim`, always going
after the nearest, catching each one it reaches until none are left.

The hunt logic is **given to you**. What you build is the ROS 2 layer around it —
an action server, a lifecycle node, a component, and a launch file.

---

## What you are given

A pure, ROS-free core library, `tracker_lib`, already written and unit-tested:

| Layer | What it does |
|---|---|
| `geometry/` | `Vec2`, `Pose2D`, angle wrapping, unicycle kinematics, nearest-target search |
| `control/` | The control law — turns toward the target, eases forward speed by aim and range |
| `hunt/` | `World` (the `name → Pose2D` map + `plan()`) and the `TurtleIO` **port** |
| `app/` | `Config` (validated tuning values) and `Hunter` (the orchestrator) |

Plus a GoogleTest suite covering all of it (`colcon test --packages-select tracker_cpp`).

**None of this code knows ROS exists.** It reaches the outside world through one
interface — `hunt::TurtleIO` — with four methods:

```cpp
virtual void        subscribe_pose(const std::string& name, std::function<void(const Pose2D&)>) = 0;
virtual void        command(const std::string& name, const control::Command&) = 0;
virtual std::string spawn(double x, double y, double theta, const std::string& name) = 0;
virtual void        kill(const std::string& name) = 0;
```

Your job lives entirely on the ROS side of that boundary. **You should not need to
modify `tracker_lib` at all.** If you find yourself editing the core to make a ROS
feature work, that is a signal the design has gone wrong — stop and reconsider.

## Prerequisites

- **ROS 2 Jazzy** with `turtlesim`, `rclcpp`, `rclcpp_action`, `rclcpp_lifecycle`,
  `rclcpp_components`, `geometry_msgs`
- A **C++23** toolchain (gcc 13+). The core uses `std::format`, ranges, and
  `std::numbers`; it will not compile on Humble.
- Bonus only: Gazebo **Harmonic** with `ros_gz_sim` and `ros_gz_bridge`

---

## Functionality

Build a working hunt on `turtlesim`:

- **Spawn** a configurable number of target turtles at random positions inside the
  arena bounds
- **Move** the hunter toward the nearest surviving target, continuously
- **Catch** each target — when the hunter comes within `collision_radius`, remove
  that turtle from the arena and from the world model
- **Terminate** cleanly once no targets remain: the hunter comes to a stop and the
  run reports what it caught

### Parity with the original rubric

This is a superset of the baseline exercise, not a replacement for it. Every
original functional requirement still has to work:

| Original requirement | Where it appears here |
|---|---|
| spawn a turtle | spawning the target field (`/spawn`) |
| move the turtle | driving the hunter via `Twist` on `/turtle1/cmd_vel` |
| kill the turtle | catching a target (`/kill`) |

---

## Design

Five requirements. Each lists what a passing submission must demonstrate.

### R1 — Expose the hunt as an action server

Define a `Hunt` action and serve it. Suggested shape:

```
# Goal
int32 target_count            # how many targets to spawn and hunt down
---
# Result
string[] caught               # target names, in the order they were caught
float64 duration_sec
---
# Feedback
string  current_target        # who the hunter is chasing right now
float64 range                 # distance to that target
int32   remaining             # targets still alive
```

**Must demonstrate:**
- The action is defined in its own interfaces package, not alongside the node code
- A goal spawns the requested targets and runs the hunt to completion
- **Feedback is published continuously while the hunt runs** — not once at the end
- The result reports every target caught
- **Cancellation works and leaves the arena safe** — a cancelled goal must publish a
  zero-velocity `Twist` so the hunter actually stops, then return `CANCELED`
- A second goal arriving while one is active is rejected, not silently queued

**Why an action and not a service:** a hunt is long-running, has meaningful
intermediate state, and a user may want to abort it. Those three properties are
exactly what actions exist for. Be prepared to say so.

### R2 — Make the hunter a lifecycle node

Convert the hunter node to `rclcpp_lifecycle::LifecycleNode` with the standard
transitions carrying real work:

| Transition | Required behavior |
|---|---|
| `on_configure` | Read parameters into `Config`, validate it, build the `World`, create the pose subscription, the `cmd_vel` publisher, the `/spawn` and `/kill` clients, and the action server. **No turtles spawned, nothing published.** |
| `on_activate` | Activate the publisher and begin accepting action goals |
| `on_deactivate` | Stop the hunter (publish a zero `Twist` **before** deactivating the publisher), abort any in-flight goal, and reject new ones |
| `on_cleanup` | Kill any surviving targets, destroy the world and all ROS entities, return to `unconfigured` |
| `on_shutdown` | Stop the hunter from whatever state it is in |

**Must demonstrate:**
- The node comes up `unconfigured` and does nothing until told to configure
- `ros2 lifecycle set /hunter deactivate` mid-hunt visibly stops the turtle
- A goal sent while the node is `inactive` is **rejected**, not queued
- `configure → activate → deactivate → cleanup → configure → activate` works twice
  in a row without a crash or a leaked turtle

### R3 — Package the hunter as a component

Register the hunter with `rclcpp_components` and load it into a container at runtime.

**Must demonstrate:**
- The node is built as a shared library and registered with
  `RCLCPP_COMPONENTS_REGISTER_NODE`
- It appears in `ros2 component types`
- It loads into a running `component_container` via `ros2 component load`
- **At least two of your nodes run in one container** — add a second component (a
  hunt monitor that subscribes to the action feedback and logs progress is enough)
- The standalone `ros2 run tracker_cpp hunter` executable still works

Note that `turtlesim_node` itself is **not** a component — it stays a separate
process in your launch file. Do not spend time trying to compose it.

### R4 — Launch the whole system from one file

A single `ros2 launch` invocation must bring up a working hunt.

**Must demonstrate:**
- `turtlesim_node`, the component container, and both components all start
- The hunter is driven to `active` automatically — no manual `ros2 lifecycle set`
- Configuration comes from a YAML parameter file, not hard-coded values
- At least one setting (target count, or a control gain) is overridable as a launch
  argument
- The launch file is documented: a comment block explaining what starts, in what
  order, and why

### R5 — Keep the core clean

The architectural requirement, and the one that ties the others together.

**Must demonstrate:**
- `tracker_lib` still builds and its tests still pass with **no ROS dependency**
- No ROS type (`Twist`, `turtlesim::msg::Pose`, `rclcpp::*`) appears above the
  `TurtleIO` boundary
- Your ROS backend is a `TurtleIO` implementation, not a rewrite of the hunt

---

## Bonus — run the hunt in Gazebo

`turtlesim` does not port to Gazebo — it is a 2D toy with its own service API. But
**the core does**, and that is the point of the exercise.

Write a third `TurtleIO` implementation that talks to Gazebo Harmonic instead of
turtlesim: spawn and remove models through the world's entity services, publish
`Twist` to a diff-drive model, and feed poses back from the odometry or pose-info
bridge.

**Must demonstrate:**
- `Hunter`, `World`, and the controller are used **completely unmodified**
- The only new code is the adapter, a launch file, and a Gazebo world/model
- A written note on what had to change in `Config` and why (arena extent and
  collision radius are no longer turtlesim's `0..11.088` box)

The control law assumes **unicycle** kinematics — drives along its heading, turns
in place, cannot strafe. A Gazebo diff-drive robot is a unicycle. That is why the
controller transfers without a single edit, and saying so is part of the bonus.

---

## Grading

| Area | Weight |
|---|---|
| Functionality — the hunt completes reliably | 25 |
| R1 Action server (feedback + cancellation) | 20 |
| R2 Lifecycle node (transitions do real work) | 20 |
| R3 Component (two nodes, one container) | 15 |
| R4 Launch file (one command, parameterized) | 10 |
| R5 Core stays ROS-free | 10 |
| **Bonus** Gazebo adapter | **+15** |

Feedback-during-execution (R1) and working `deactivate` (R2) are the two places
submissions most often fake it. Both are checked by running the system, not by
reading the code.

## Deliverables

1. A buildable `colcon` workspace — `colcon build && colcon test` clean
2. One launch file that runs the whole system
3. A YAML parameter file
4. A short `README` covering: how to run it, which node is which, and one paragraph
   on why each of the action / lifecycle / component choices fits the feature it
   was applied to

---

<details>
<summary>Original rubric (superseded)</summary>

**Functionality:** spawn a turtle · move the turtle in a circle · kill the turtle

**Design:** incorporate MoveTurtle into an ActionServer · use a LifeCycle node
(activate and deactivate the server) · transform to a Component · add a launch
file · bonus: adapt the turtlesim application to run in Gazebo

</details>
