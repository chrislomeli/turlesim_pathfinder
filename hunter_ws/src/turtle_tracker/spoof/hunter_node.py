"""The controller -- written as the ROS node will be.

`on_pose` IS the subscription callback. Read it and picture the rclpy version:
the only differences are the transport calls, marked `# ROS:` below. The hunt
logic (`world.plan()`, the adapter conversions, the kill-on-hit) is identical
on macOS and on Linux.

    macOS (here)                        Linux (rclpy)
    ------------------------------      --------------------------------------
    sim.subscribe_pose(name, cb)        self.create_subscription(Pose, ...)
    sim.cmd_vel(name, twist)            self.cmd_pub.publish(twist)
    sim.kill(name)                      self.kill_client.call_async(Kill...)
    sim.spawn(x, y, theta, name)        self.spawn_client.call_async(Spawn...)
"""

from __future__ import annotations

import random

from turtle_tracker.adapter import pose_to_state, command_to_twist
from tracker_pkg.tracker_pkg.geometry.config import Config
from turtle_tracker.messages import Pose
from turtle_tracker.spoof.fake_turtlesim import FakeTurtlesim


class HunterNode:
    def __init__(self, sim: FakeTurtlesim, config: Config | None = None) -> None:
        self.sim = sim
        self.config = config or Config()
        self.world = self.config.build_world()  # hunter starts at the default center
        self.caught: list[str] = []
        self.done = False

        # ROS: self.create_subscription(Pose, f"/{hunter}/pose", self.on_pose, 10)
        self.sim.subscribe_pose(self.world.hunter, self.on_pose)

    def spawn_targets(self, n: int, rng: random.Random) -> list[str]:
        """Spawn n targets into both our world-belief and the simulator.

        We pick separated positions via the world (honouring min_separation),
        then mirror each into the sim with the same name. On Linux you'd instead
        call the /spawn service and record the name it returns.
        """
        names = self.world.populate(n, rng)
        for name in names:
            state = self.world.turtles[name]
            self.sim.spawn(state.x, state.y, state.theta, name=name)  # ROS: /spawn
        return names

    def on_pose(self, msg: Pose) -> None:
        """Subscription callback: a fresh hunter pose arrived -> act on it."""
        # 1. Update our belief of where the hunter is.
        self.world.turtles[self.world.hunter] = pose_to_state(msg)

        # 2. Decide (pure: nearest target, command, collision) -- no movement.
        result = self.world.plan()

        # 3. If we've caught one, remove it here and in the simulator.
        if result.hit is not None:
            self.sim.kill(result.hit)                 # ROS: /kill service
            del self.world.turtles[result.hit]
            self.caught.append(result.hit)

        # 4. Send the velocity command.
        self.sim.cmd_vel(                             # ROS: cmd_vel publisher
            self.world.hunter, command_to_twist(result.command)
        )

        if result.done:
            self.done = True
