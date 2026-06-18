"""A 2D pose: position plus heading.

`Pose2D` is the pure-geometry notion of "where something is and which way it
faces" -- (x, y, theta) -- the same thing robotics libraries call a Pose2D. It
is the in-domain twin of a ROS Pose *message*, minus the velocity fields the
controller never needs; the `TurtleIO` boundary converts between the two, so
this stays free of any ROS or message types.
"""

from __future__ import annotations

from dataclasses import dataclass

from tracker_pkg.geometry.core.vec2 import Vec2


@dataclass(frozen=True, slots=True)
class Pose2D:
    pos: Vec2
    theta: float = 0.0

    @property
    def x(self) -> float:
        return self.pos.x

    @property
    def y(self) -> float:
        return self.pos.y

    def heading(self) -> Vec2:
        """Unit vector pointing along `theta`."""
        return Vec2.from_angle(self.theta)
