"""The edge of the system: convert between ROS messages and core values.

These functions are deliberately duck-typed -- they read/write plain `.x`,
`.theta`, `.linear.x` attributes -- so they work against the wrappers in
`messages.py` now and against the real rclpy message objects later, with no
change. This is the *only* place that knows both worlds.
"""

from __future__ import annotations

from tracker_pkg.tracker_pkg.geometry.core import Vec2, Pose2D, Command
from turtle_tracker.messages import Pose, Twist


def pose_to_state(pose) -> Pose2D:
    """ROS Pose -> Pose2D. Drops the velocity fields, which the controller
    doesn't need. This is what a pose-subscription callback would feed the
    world: `world.set(name, pose_to_state(msg))`."""
    return Pose2D(Vec2(pose.x, pose.y), pose.theta)


def state_to_pose(state: Pose2D) -> Pose:
    """Pose2D -> ROS Pose (velocity fields left at zero)."""
    return Pose(x=state.x, y=state.y, theta=state.theta)


def command_to_twist(command: Command, twist: Twist | None = None) -> Twist:
    """Body-frame Command -> ROS Twist.

    Only forward speed (linear.x) and yaw rate (angular.z) are set -- a
    unicycle has no other controllable axes. Pass an existing `twist` to fill
    it in place (matching how you'd reuse a message), or get a fresh one.
    """
    twist = twist if twist is not None else Twist()
    twist.linear.x = command.linear
    twist.angular.z = command.angular
    return twist
