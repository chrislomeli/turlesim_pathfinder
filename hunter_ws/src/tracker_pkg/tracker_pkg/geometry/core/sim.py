"""A minimal kinematic simulator.

This is the stand-in for turtlesim while developing the math: given a current
pose and a body-frame command, integrate one timestep forward. It uses the
same unicycle model turtlesim does, so behaviour here should transfer.

This exists for tests and offline tuning only — the real node gets its pose
from turtlesim and never calls this.
"""

from __future__ import annotations

from tracker_pkg.geometry.core.vec2 import Vec2
from tracker_pkg.geometry.core.control import Command, wrap_to_pi


def simulate_step(
    position: Vec2,
    theta: float,
    command: Command,
    dt: float,
) -> tuple[Vec2, float]:
    """Advance the unicycle by `dt` seconds under `command`.

    Simple explicit (forward-Euler) integration: move along the *current*
    heading, then update the heading. Fine for small dt; the real plant is
    turtlesim, so we don't need a higher-order integrator here.
    """
    facing = Vec2.from_angle(theta)
    new_position = position + facing * (command.linear * dt)
    new_theta = wrap_to_pi(theta + command.angular * dt)
    return new_position, new_theta
