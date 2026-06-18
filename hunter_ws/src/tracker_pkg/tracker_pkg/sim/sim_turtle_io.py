"""An offline, async stand-in for turtlesim that satisfies `TurtleIO`.

It holds the *ground truth* poses (what real turtlesim would know) and integrates
each turtle from its latched `Command` using the same `simulate_step` the core
uses -- because turtlesim *is* the integrator. The hunt logic never sees this;
it only sees the `Pose2D` values we publish to its callbacks.

Unlike the real transport, this speaks pure core values at the boundary
(`Pose2D` out, `Command` in) -- so there are no ROS message types here at all.
The async loop lets the node react to poses as events, the same shape as a real
subscription, just without rclpy.
"""

from __future__ import annotations

import asyncio
from collections.abc import Callable

from tracker_pkg.geometry.core import Vec2, Pose2D, Command, simulate_step

CENTER = Vec2(5.544, 5.544)  # where turtlesim drops turtle1


class SimTurtleIO:
    def __init__(self, dt: float = 0.05, hunter: str = "turtle1") -> None:
        self.dt, self.hunter = dt, hunter
        self._truth: dict[str, Pose2D] = {hunter: Pose2D(CENTER, 0.0)}
        self._cmd: dict[str, Command] = {hunter: Command(0.0, 0.0)}
        self._subs: dict[str, list[Callable[[Pose2D], None]]] = {}
        self._next_id = 2  # turtle1 is the hunter

    # --- TurtleIO ----------------------------------------------------------
    def spawn(self, x: float, y: float, theta: float = 0.0, name: str | None = None) -> str:
        if name is None:
            name = f"turtle{self._next_id}"
            self._next_id += 1
        self._truth[name] = Pose2D(Vec2(x, y), theta)
        self._cmd[name] = Command(0.0, 0.0)  # no command -> it sits still
        return name

    def kill(self, name: str) -> None:
        self._truth.pop(name, None)
        self._cmd.pop(name, None)

    def command(self, name: str, command: Command) -> None:
        """Latch the latest command for `name` (applied each tick)."""
        if name in self._cmd:
            self._cmd[name] = command

    def subscribe_pose(self, name: str, callback: Callable[[Pose2D], None]) -> None:
        self._subs.setdefault(name, []).append(callback)

    # --- physics -----------------------------------------------------------
    def _integrate(self) -> None:
        """Move every turtle one tick by its latched command (turtlesim's job).

        A turtle with no command (the stationary targets) is left untouched, so
        its heading doesn't drift from re-wrapping a zero rotation each tick.
        """
        for name in list(self._truth):
            cmd = self._cmd.get(name, Command(0.0, 0.0))
            if cmd.linear == 0.0 and cmd.angular == 0.0:
                continue
            state = self._truth[name]
            pos, theta = simulate_step(state.pos, state.theta, cmd, self.dt)
            self._truth[name] = Pose2D(pos, theta)

    def _publish(self) -> None:
        """Deliver the latest Pose2D for every subscribed turtle to its callbacks."""
        for name, callbacks in list(self._subs.items()):
            if name not in self._truth:
                continue
            pose = self._truth[name]  # already a Pose2D -- no conversion needed
            for callback in list(callbacks):
                callback(pose)

    async def run(self, until: Callable[[], bool] | None = None, max_time: float = 120.0) -> float:
        """Run the physics loop until `until()` is true (or `max_time`).

        Order per tick: publish current poses (the node reacts and may issue a
        new command / kill), then integrate. `asyncio.sleep(0)` just yields, so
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
