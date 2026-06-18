from __future__ import annotations
from collections.abc import Callable
from typing import Protocol

from tracker_pkg.geometry.core.control import Command
from tracker_pkg.geometry.core.pose import Pose2D




class TurtleIO(Protocol):
    """Everything the hunt needs from the outside world, in pure core values.
    Sim and ROS each implement this; nothing above it knows which it's talking to."""

    def subscribe_pose(self, name: str, callback: Callable[[Pose2D], None]) -> None:
        """Deliver `name`'s pose as a Pose2D to `callback` as it arrives."""
        ...

    def command(self, name: str, command: Command) -> None:
        """Send a body-frame velocity command (latched until the next one)."""
        ...

    def spawn(self, x: float, y: float, theta: float, name: str) -> str:
        """Create a turtle; return its actual name."""
        ...

    def kill(self, name: str) -> None:
        """Remove a turtle. Fire-and-forget."""
        ...
