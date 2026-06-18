from __future__ import annotations
from collections.abc import Callable

import rclpy
from rclpy.node import Node
from tracker_pkg.geometry.core.vec2 import Vec2
from turtlesim.msg import Pose
from turtlesim.srv import Spawn, Kill
from geometry_msgs.msg import Twist

from tracker_pkg.geometry.core.control import Command
from tracker_pkg.geometry.core.pose import Pose2D



class RosTurtleIO(Node):
    """TurtleIO backed by real turtlesim. Converts ROS messages <-> core values
    at the wire, so nothing above ever sees a Twist or a ROS Pose."""

    def __init__(self, node_name: str = "turtle_hunter") -> None:
        super().__init__(node_name)
        self._pubs: dict[str, "rclpy.publisher.Publisher"] = {}
        self._spawn = self.create_client(Spawn, "/spawn")
        self._kill = self.create_client(Kill, "/kill")

    def wait_ready(self, timeout: float = 5.0) -> None:
        """Block until /spawn and /kill exist — call once before spawn_targets."""
        self._spawn.wait_for_service(timeout_sec=timeout)
        self._kill.wait_for_service(timeout_sec=timeout)

    def subscribe_pose(self, name: str, callback: Callable[[Pose2D], None]) -> None:
        def _on_msg(msg: Pose) -> None:                       # ROS Pose -> Pose2D here
            callback(Pose2D(Vec2(msg.x, msg.y), msg.theta))
        self.create_subscription(Pose, f"/{name}/pose", _on_msg, 10)

    def command(self, name: str, command: Command) -> None:
        pub = self._pubs.get(name)
        if pub is None:
            pub = self._pubs[name] = self.create_publisher(Twist, f"/{name}/cmd_vel", 10)
        twist = Twist()                                       # Command -> Twist here
        twist.linear.x = command.linear
        twist.angular.z = command.angular
        pub.publish(twist)

    def spawn(self, x: float, y: float, theta: float, name: str) -> str:
        req = Spawn.Request()
        req.x, req.y, req.theta, req.name = x, y, theta, name
        self._spawn.call_async(req)        # fire-and-forget; we always pass a name…
        return name                        # …so we can trust it (see note)

    def kill(self, name: str) -> None:
        req = Kill.Request()
        req.name = name
        self._kill.call_async(req)         # fire-and-forget; belief already updated upstream
