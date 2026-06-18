"""Entry point for the real hunt on turtlesim.

Run turtlesim in one terminal:

    ros2 run turtlesim turtlesim_node

then this node:

    ros2 run tracker_pkg hunter

`RosTurtleIO` is the only ROS-aware object; `Hunter` drives the hunt off the
pose subscription, and `rclpy.spin` owns the loop (the ROS equivalent of
`asyncio.run` in the sim demo).
"""

from __future__ import annotations

import random

import rclpy

from tracker_pkg.geometry.config import Config
from tracker_pkg.hunter import Hunter
from tracker_pkg.ros.turtle_io import RosTurtleIO


def main(args=None) -> None:
    rclpy.init(args=args)
    io = RosTurtleIO()
    io.wait_ready()
    hunter = Hunter(io, Config())
    hunter.spawn_targets(6, random.Random())
    try:
        rclpy.spin(io)  # executor drives on_pose via the pose subscription
    except KeyboardInterrupt:
        pass
    finally:
        io.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
