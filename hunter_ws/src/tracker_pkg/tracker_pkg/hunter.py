

from tracker_pkg.geometry.config import Config
from tracker_pkg.geometry.core.control import Command
from tracker_pkg.geometry.core.pose import Pose2D
from tracker_pkg.geometry.ports import TurtleIO


class Hunter:
    def __init__(self, io: TurtleIO, config: Config | None = None) -> None:
        self.io = io
        self.config = config or Config()
        self.world = self.config.build_world()
        self.caught: list[str] = []
        self.done = False
        self.io.subscribe_pose(self.world.hunter, self.on_pose)

    def spawn_targets(self, n, rng):
        names = self.world.populate(n, rng)
        for name in names:
            s = self.world.turtles[name]
            self.io.spawn(s.x, s.y, s.theta, name=name)
        return names

    def on_pose(self, pose: Pose2D) -> None:           # Pose2D, not a ROS Pose
        self.world.turtles[self.world.hunter] = pose
        result = self.world.plan()

        if result.hit is not None:
            self.io.kill(result.hit)
            del self.world.turtles[result.hit]
            self.caught.append(result.hit)

        if result.done:
            self.io.command(self.world.hunter, Command(0.0, 0.0))   # stop-on-done fix
            self.done = True
            return

        self.io.command(self.world.hunter, result.command)         # Command, not Twist
