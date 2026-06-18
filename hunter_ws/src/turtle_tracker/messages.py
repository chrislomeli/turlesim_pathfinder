"""Stand-ins for the ROS message types we use, with identical field layout.

On macOS there is no rclpy, so these let us define and test the adapter
boundary here. On Linux you delete this module and instead import the real
types -- the field names match exactly, so nothing downstream changes:

    from turtlesim.msg import Pose
    from geometry_msgs.msg import Twist, Vector3

These mirror:
  * turtlesim/msg/Pose      (x, y, theta, linear_velocity, angular_velocity)
  * geometry_msgs/msg/Twist (linear: Vector3, angular: Vector3)
  * geometry_msgs/msg/Vector3 (x, y, z)

They are mutable, like real ROS messages (you assign `twist.linear.x = ...`).
"""

from __future__ import annotations

from dataclasses import dataclass, field


@dataclass
class Vector3:
    x: float = 0.0
    y: float = 0.0
    z: float = 0.0


@dataclass
class Twist:
    linear: Vector3 = field(default_factory=Vector3)
    angular: Vector3 = field(default_factory=Vector3)


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    theta: float = 0.0
    linear_velocity: float = 0.0
    angular_velocity: float = 0.0
