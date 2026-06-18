"""Pure-math tracking core.

No ROS, no I/O, no global state. Everything in this package operates on
plain values (`Vec2`, floats) so it can be unit-tested without a running
node. ROS `Pose`/`Twist` conversion lives outside, in each `TurtleIO` impl.
"""

from tracker_pkg.geometry.core.vec2 import Vec2
from tracker_pkg.geometry.core.pose import Pose2D
from tracker_pkg.geometry.core.control import (
    wrap_to_pi,
    compute_velocity,
    Command,
    ControlParams,
)
from tracker_pkg.geometry.core.targets import nearest_target, has_collided
from tracker_pkg.geometry.core.sim import simulate_step

__all__ = [
    "Vec2",
    "Pose2D",
    "wrap_to_pi",
    "compute_velocity",
    "Command",
    "ControlParams",
    "nearest_target",
    "has_collided",
    "simulate_step",
]
