# Capstone Implementation Plan — instructor notes

Companion to [rubric.md](rubric.md). This is the reference-solution roadmap: what
actually has to change in `hunter_cpp_ws`, in what order, and where students will
get stuck.

**Verdict: feasible.** The hunt already satisfies every functional item in the
original rubric, and the existing ports/adapters split is precisely the structure
the Design section asks students to demonstrate. The work is concentrated in
`ros/` — the pure core is untouched.

---

## 1. Target architecture

```
                    ┌──────────── component_container_mt ────────────┐
                    │                                                │
  ros2 action ─────▶│  HunterComponent : LifecycleNode               │
  send_goal         │    ├─ rclcpp_action::Server<Hunt>              │
                    │    ├─ app::Hunter  (given)                     │
                    │    ├─ hunt::World  (given)                     │
                    │    └─ RosTurtleIO : hunt::TurtleIO             │
                    │           │                                    │
                    │  HuntMonitorComponent : Node                   │
                    │    └─ logs feedback / republishes status       │
                    └───────────┼────────────────────────────────────┘
                                │  /spawn  /kill  /turtle1/cmd_vel  /turtle1/pose
                                ▼
                          turtlesim_node   (separate process — not a component)
```

### Package layout after the work

```
hunter_cpp_ws/src/
├── tracker_interfaces/          ← NEW. Interface-only package.
│   ├── action/Hunt.action
│   ├── CMakeLists.txt           rosidl_generate_interfaces
│   └── package.xml
└── tracker_cpp/
    ├── src/                     ← UNCHANGED. tracker_lib, ROS-free.
    ├── ros/
    │   ├── ros_turtle_io.{hpp,cpp}     MODIFIED — LifecycleNode-aware
    │   ├── hunter_component.{hpp,cpp}  NEW — lifecycle + action server
    │   ├── hunt_monitor.{hpp,cpp}      NEW — second component
    │   └── main.cpp                    REWRITTEN — thin standalone runner
    ├── launch/hunt.launch.py    NEW
    ├── config/hunter.yaml       NEW
    └── tests/                   ← UNCHANGED
```

**Why a separate interfaces package.** Mixing `rosidl_generate_interfaces` into
`tracker_cpp` — which also builds a library, an executable, a component, and
gtest targets — means fighting the generated-target linking dance for no benefit.
`tracker_interfaces` also keeps the action definition reusable by the Gazebo bonus
without dragging in the turtlesim dependency.

---

## 2. Work breakdown

### W0 — `tracker_interfaces` package
New `ament_cmake` package, `Hunt.action` as specified in the rubric,
`rosidl_generate_interfaces` + `rosidl_default_generators`. Verify with
`ros2 interface show tracker_interfaces/action/Hunt`.

*Half a day. No dependency on anything else — do it first.*

### W1 — `RosTurtleIO` becomes lifecycle-aware
[ros/ros_turtle_io.hpp:40](hunter_cpp_ws/src/tracker_cpp/ros/ros_turtle_io.hpp#L40)
currently inherits `rclcpp::Node`. It should stop inheriting a node at all.

**Recommended change:** make `RosTurtleIO` take the node's interfaces by reference
instead of *being* a node:

```cpp
class RosTurtleIO : public hunt::TurtleIO {
public:
    explicit RosTurtleIO(rclcpp_lifecycle::LifecycleNode* node);
    void activate();     // publisher on_activate
    void deactivate();   // publisher on_deactivate
    void reset();        // drop subs/pubs/clients — for on_cleanup
    ...
};
```

This is strictly better than the current double inheritance: it separates "is a
node" from "is the I/O boundary," and it is what makes the component version
possible at all. Worth calling out in the tutorial as a design improvement, not
just a mechanical port.

**The map fields barely matter.** `pubs_` and `subs_` look like they need careful
lifecycle handling, but trace the call sites: `command()` is only ever invoked from
[Hunter.cpp:41](hunter_cpp_ws/src/tracker_cpp/src/app/Hunter.cpp#L41) with
`world_.hunter_name()`, and `subscribe_pose()` only from
[Hunter.cpp:12](hunter_cpp_ws/src/tracker_cpp/src/app/Hunter.cpp#L12), also for the
hunter. Targets are spawned and killed but never commanded or subscribed. **Both
containers hold exactly one entry, always** — `turtle1`. So the lazy publisher
cache can simply be created eagerly in `on_configure`, sidestepping the whole
"publisher created after activation starts deactivated" trap.

*One day.*

### W2 — `HunterComponent` — lifecycle skeleton
New class, `rclcpp_lifecycle::LifecycleNode`, constructible from
`rclcpp::NodeOptions`. Implement the five transitions per the rubric table.

`Hunter` is non-movable by design
([main.cpp:22-27](hunter_cpp_ws/src/tracker_cpp/ros/main.cpp#L22-L27)), so hold it
as `std::optional<app::Hunter>` and `emplace()` in `on_configure` / `reset()` in
`on_cleanup`. `std::optional::emplace` constructs in place and needs no move —
the non-movability is preserved, not worked around.

*Two days. This is where the lifetime gotcha lands — see §3.1.*

### W3 — Action server
Add `rclcpp_action::Server<Hunt>` to the component, created in `on_configure`.

**Execution model — recommend the deferred/event-driven pattern.** Do *not* spawn
a worker thread from `handle_accepted`. Instead store the goal handle as a member
and return immediately; turtlesim's ~62 Hz pose stream is already the clock, and
`Hunter::on_pose` already runs the whole hunt tick. The action then becomes:

- `handle_goal` — reject if not ACTIVE, reject if a goal is already active,
  otherwise accept
- `handle_accepted` — store the handle, spawn targets, record the start time
- inside the pose path — publish feedback, and on `result.done` succeed the goal
- `handle_cancel` — set a flag; the next pose tick publishes a zero `Twist`,
  calls `canceled()`, and clears the handle

This keeps a single-threaded executor viable, needs no mutex, and requires **zero
changes to `Hunter` or `World`**. The threaded alternative (worker loop + reentrant
callback groups + `MultiThreadedExecutor` + a pose mutex) is the more commonly
taught pattern but is strictly more machinery here, and it invites deadlocks that
will eat student time on something the rubric is not testing.

The one wrinkle: `Hunter::on_pose` currently owns the whole tick and reports
nothing outward. Give the component visibility without touching the core by having
it read `world_.plan()`-adjacent state — or, cleanest, add an optional observer
callback to `Hunter` that the component installs. If you take the observer route,
that is the *one* sanctioned core edit; note it explicitly in the student handout
so R5 does not look violated.

*Two days.*

### W4 — Component registration + second component
`RCLCPP_COMPONENTS_REGISTER_NODE(tracker::ros::HunterComponent)`, build as
`SHARED`, `rclcpp_components_register_nodes`. `LifecycleNode` exposes
`get_node_base_interface()`, which is what the component factory needs — lifecycle
components work in Jazzy.

Second component: `HuntMonitor`, a plain `Node` that subscribes to the action
feedback topic and logs progress. It exists to make the container hold two nodes so
composition is actually demonstrated rather than asserted.

*An alternative second component — splitting arena population into a
`target_manager` — is more architecturally interesting but fights the existing
design, where `World` owns the complete turtle map. The monitor is the honest
choice for a teaching project.*

Rewrite `main.cpp` as a thin standalone runner (construct the component, spin it)
so `ros2 run tracker_cpp hunter` keeps working and students can see the manual-vs-
composed contrast.

*One day.*

### W5 — Launch + parameters
`config/hunter.yaml` mapping every `Config` field to a ROS parameter.
`launch/hunt.launch.py` starting `turtlesim_node`, a `ComposableNodeContainer` with
both components, and the lifecycle transitions. See §3.4 for the constraint that
makes this less obvious than it looks.

*One day.*

### W6 — Docs + reference solution polish
Update the workspace README, write the "why this abstraction fits this feature"
paragraph the rubric asks students for, and verify the double
configure→activate→deactivate→cleanup cycle.

*One day.*

**Total: ~8–9 working days for the reference solution.** Student effort will be
higher; budget three to four weeks of part-time work.

---

## 3. The five things that will bite

These are the plan's real value — each is a genuine gotcha, and each is a good
teaching moment if you surface it before students hit it.

### 3.1 Callback lifetime moves from `main` to composition
`Hunter`'s constructor hands `this` to `io.subscribe_pose` as a capturing lambda
([Hunter.cpp:12](hunter_cpp_ws/src/tracker_cpp/src/app/Hunter.cpp#L12)). Today
that is made safe by declaration order in `main` — the comment block at
[main.cpp:22-27](hunter_cpp_ws/src/tracker_cpp/ros/main.cpp#L22-L27) spells it out.

Under a component there is no `main`, so that reasoning has to be replaced:
**`on_cleanup` must tear down the pose subscription before destroying `Hunter`.**
Get the order backwards and a queued pose callback fires at a destroyed object —
an intermittent, hard-to-debug crash that will only show up on the second
lifecycle cycle. That is exactly why the rubric requires configure/cleanup twice.

The extensive `main.cpp` comment becomes stale the moment W4 lands. Rewrite it
rather than deleting it — the "why non-movable" reasoning is still true, the
mechanism enforcing it just changed.

### 3.2 Zero-`Twist` ordering on deactivate
A deactivated `LifecyclePublisher` silently drops messages. So `on_deactivate`
must publish the stop command **first**, then deactivate the publisher. Reverse
the order and the turtle keeps its last velocity and drives into the wall — a
vivid, memorable failure that makes the lesson stick.

### 3.3 Turtlesim is not composable
Confirmed on this machine: Jazzy's turtlesim ships `turtlesim_node`,
`draw_square`, `mimic`, and `turtle_teleop_key` as executables, with **no entry in
the `rclcpp_components` resource index**. It cannot be loaded into your container.
Say this in the handout or students will lose an afternoon to it.

### 3.4 Launch cannot auto-transition a *composed* lifecycle node
`launch_ros`'s lifecycle machinery — `LifecycleNode` action plus `EmitEvent` /
`RegisterEventHandler` — keys off the launch *action*, not off a node loaded into a
container. A `ComposableNode` gets no lifecycle event plumbing.

Three ways out, in order of preference for this project:

1. **`ExecuteProcess` calling `ros2 lifecycle set`**, chained off a
   `RegisterEventHandler` on container startup. Ugly but explicit and easy to read
   — students see exactly what transition fires when.
2. A small lifecycle-manager node of your own, in the same container.
3. `nav2_lifecycle_manager` — the production answer, but a heavy dependency for a
   tutorial.

Go with (1) and note (3) as what real systems do. *Worth re-verifying against the
Jazzy `launch_ros` you're targeting before finalizing the handout.*

### 3.5 Rejecting goals when inactive
The action server is created in `on_configure` and therefore exists — and answers —
while the node is `inactive`. `handle_goal` must explicitly check current state and
return `REJECT`. This is the single most-faked requirement in the rubric; check it
by actually sending a goal to an inactive node.

---

## 4. Gazebo bonus — sketch

Jazzy pairs with **Gazebo Harmonic** via `ros_gz_sim` / `ros_gz_bridge`.

New `GzTurtleIO : hunt::TurtleIO`, sitting beside `RosTurtleIO` as a third backend:

| `TurtleIO` method | Gazebo mechanism |
|---|---|
| `spawn` | world entity-creation service, with a diff-drive model SDF |
| `kill` | world entity-removal service |
| `command` | `Twist` to the diff-drive plugin's `cmd_vel` topic, bridged |
| `subscribe_pose` | model odometry or the world pose-info topic, bridged |

**The payoff, and the thing to make students articulate:** the control law assumes
unicycle kinematics, and a diff-drive robot *is* a unicycle. The controller,
`World`, and `Hunter` transfer with zero edits. The only other change is `Config` —
`arena` and `bounds` are currently turtlesim's `0..11.088` box
([config.hpp:58-59](hunter_cpp_ws/src/tracker_cpp/src/app/config.hpp#L58-L59)) and
`collision_radius` is tuned to turtle-sized sprites. Retuning those is a
parameter-file change, which is a nice demonstration that `Config` was the right
trust boundary.

Exact service and topic names vary across Gazebo versions — pin them against your
installed Harmonic before writing the handout rather than trusting any single
tutorial.

*Estimate: two to three days, most of it in world/model authoring and bridge YAML
rather than C++.*

---

## 5. Open decisions

- **Observer hook in `Hunter` (W3).** Needed for action feedback without reaching
  into the core. Either add it and sanction it explicitly, or have the component
  derive feedback from its own copy of `world_.plan()`. Cleaner: the hook.
- **Executor choice.** The plan assumes single-threaded per W3. If you want to
  teach `MultiThreadedExecutor` and callback groups, W3 is where that lesson goes —
  at the cost of about a day and some deadlock risk.
- **Distribution.** Deciding whether students get `tracker_lib` as a source drop, a
  git submodule, or a prebuilt binary package changes the handout's setup section.
