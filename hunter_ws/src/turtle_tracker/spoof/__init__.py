"""An async stand-in for turtlesim, so the event-driven node architecture can
be exercised on macOS before moving to a real ROS box.

`FakeTurtlesim` owns the ground-truth turtles, integrates their motion from the
cmd_vel commands it receives, and publishes Pose messages -- the same surface
(`/pose`, `/cmd_vel`, `/spawn`, `/kill`) the real node will talk to. `HunterNode`
is the controller written against that surface; its body is what the rclpy node
will be, with only the transport calls swapped.
"""
