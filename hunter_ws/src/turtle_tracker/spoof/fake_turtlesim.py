"""A minimal async fake of turtlesim.

It mirrors the four things the real node touches:
  * `subscribe_pose(name, cb)`  -> like subscribing to /<name>/pose
  * `cmd_vel(name, twist)`      -> like publishing to /<name>/cmd_vel
  * `spawn(x, y, theta, name)`  -> like the /spawn service
  * `kill(name)`                -> like the /kill service

Internally it holds the *ground truth* poses (what the real turtlesim would
know) and integrates each turtle from its latest cmd_vel using the very same
`simulate_step` the offline world used -- because turtlesim *is* the integrator.
The control logic never sees this; it only sees the Pose messages we publish.

Async on purpose: the physics loop is a coroutine, and pose "publishing" calls
the subscriber callbacks, so the node reacts to poses as events -- the same
shape as a real subscription, just without rclpy.
"""

from __future__ import annotations

import asyncio
from collections.abc import Callable

from tracker_pkg.tracker_pkg.geometry.core import Vec2, Pose2D, Command, simulate_step
from turtle_tracker.adapter import state_to_pose
from turtle_tracker.messages import Pose, Twist

CENTER = Vec2(5.544, 5.544)  # where turtlesim drops turtle1


class FakeTurtlesim:
    def __init__(self, dt: float = 0.05, hunter: str = "turtle1") -> None:
        self.dt = dt
        self.hunter = hunter
        self._truth: dict[str, Pose2D] = {hunter: Pose2D(CENTER, 0.0)}
        self._cmd: dict[str, Twist] = {hunter: Twist()}
        self._subs: dict[str, list[Callable[[Pose], None]]] = {}
        self._next_id = 2  # turtle1 is the hunter

    # --- "services" --------------------------------------------------------
    def spawn(self, x: float, y: float, theta: float = 0.0, name: str | None = None) -> str:
        """Place a new (stationary) turtle and return its name."""
        if name is None:
            name = f"turtle{self._next_id}"
            self._next_id += 1
        self._truth[name] = Pose2D(Vec2(x, y), theta)
        self._cmd[name] = Twist()  # no command -> it sits still
        return name

    def kill(self, name: str) -> None:
        self._truth.pop(name, None)
        self._cmd.pop(name, None)

    # --- "topics" ----------------------------------------------------------
    def cmd_vel(self, name: str, twist: Twist) -> None:
        """Latch the latest velocity command for `name` (applied each tick)."""
        if name in self._cmd:
            self._cmd[name] = twist

    def subscribe_pose(self, name: str, callback: Callable[[Pose], None]) -> None:
        self._subs.setdefault(name, []).append(callback)

    # --- physics -----------------------------------------------------------
    def _integrate(self) -> None:
        """Move every turtle one tick by its latched command (turtlesim's job).

        A turtle with no command (the targets, which never get a cmd_vel) is
        left untouched -- so it stays exactly put, rather than its heading
        drifting from re-wrapping a zero rotation each tick.
        """
        for name in list(self._truth):
            twist = self._cmd.get(name, Twist())
            if twist.linear.x == 0.0 and twist.angular.z == 0.0:
                continue
            command = Command(twist.linear.x, twist.angular.z)
            state = self._truth[name]
            pos, theta = simulate_step(state.pos, state.theta, command, self.dt)
            self._truth[name] = Pose2D(pos, theta)

    def _publish(self) -> None:
        """Deliver the latest Pose for every subscribed turtle to its callbacks."""
        for name, callbacks in list(self._subs.items()):
            if name not in self._truth:
                continue
            msg = state_to_pose(self._truth[name])
            for callback in list(callbacks):
                callback(msg)

    async def run(self, until: Callable[[], bool] | None = None, max_time: float = 120.0) -> float:
        """Run the physics loop until `until()` is true (or `max_time`).

        Order per tick: publish current poses (the node reacts and may issue a
        new cmd_vel / kill), then integrate. `asyncio.sleep(0)` just yields, so
        this runs as fast as possible; swap in `sleep(self.dt)` to watch it in
        real time. Returns elapsed sim seconds.
        """
        t = 0.0
        while t < max_time:
            self._publish()
            if until is not None and until():
                return t
            self._integrate()
            await asyncio.sleep(0)
            t += self.dt
        return t
