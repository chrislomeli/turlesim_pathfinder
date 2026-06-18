"""The world map: every turtle keyed by name, plus the hunt logic over it.

State is a `dict[str, Pose2D]` -- exactly what you'd hold in the ROS node, where
each `/turtleN/pose` subscription updates one entry (after `RosTurtleIO` converts
the incoming ROS Pose to a Pose2D). The hunter is just another named turtle in
that same map; "targets" are everyone else.

This layer is pure (no ROS, no message types): it composes the core math over
`Pose2D` values, so the whole hunt can be simulated and tested offline. The
real node feeds it `Pose2D`s at the boundary and replaces `step`'s integrator
with turtlesim doing the moving.
"""

from __future__ import annotations

from dataclasses import dataclass
import random

from tracker_pkg.geometry.core import (
    Vec2,
    Pose2D,
    Command,
    ControlParams,
    compute_velocity,
    simulate_step,
    nearest_target,
    has_collided,
)

# turtlesim's arena runs ~0..11.08 on both axes; keep a margin off the walls.
DEFAULT_BOUNDS = (0.5, 10.5)
DEFAULT_SPAWN = Vec2(5.544, 5.544)  # turtlesim's center, where turtle1 starts


@dataclass(frozen=True)
class StepResult:
    """What happened in one tick of the hunt."""

    command: Command          # what we told the hunter to do
    target: str | None        # name of the turtle being chased (None if none left)
    hit: str | None           # name removed this tick from a collision, else None
    done: bool                # True once no targets remain


class World:
    def __init__(
        self,
        *,
        hunter: str = "turtle1",
        hunter_state: Pose2D | None = None,
        bounds: tuple[float, float] = DEFAULT_BOUNDS,
        collision_radius: float = 0.5,
        control: ControlParams = ControlParams(),
        min_separation: float = 0.0,
    ) -> None:
        self.hunter = hunter
        self.bounds = bounds
        self.collision_radius = collision_radius
        self.control = control
        self.min_separation = min_separation
        # The single source of truth: name -> latest Pose2D.
        self.turtles: dict[str, Pose2D] = {
            hunter: hunter_state
            if hunter_state is not None
            else Pose2D(DEFAULT_SPAWN, 0.0)
        }
        self._spawn_counter = 0

    # --- population --------------------------------------------------------
    @property
    def targets(self) -> list[str]:
        """Names of all turtles that aren't the hunter."""
        return [name for name in self.turtles if name != self.hunter]

    def spawn(self, position: Vec2, name: str | None = None, theta: float = 0.0) -> str:
        """Add a target turtle at `position`. Auto-names if none given."""
        if name is None:
            self._spawn_counter += 1
            name = f"target{self._spawn_counter}"
        self.turtles[name] = Pose2D(position, theta)
        return name

    def spawn_random(
        self, rng: random.Random, name: str | None = None, max_attempts: int = 100
    ) -> str:
        """Spawn a target at a uniformly random point inside the bounds.

        If `min_separation > 0`, uses rejection sampling so the new turtle is at
        least that far from every existing turtle (the hunter included) -- so
        targets don't land on top of each other or on the hunter. Raises if a
        clear spot can't be found in `max_attempts` tries (bounds too crowded).
        """
        lo, hi = self.bounds
        for _ in range(max_attempts):
            position = Vec2(rng.uniform(lo, hi), rng.uniform(lo, hi))
            if self._is_clear(position):
                return self.spawn(position, name=name, theta=rng.uniform(-3.14159, 3.14159))
        raise RuntimeError(
            f"could not place a turtle {self.min_separation} apart within "
            f"{max_attempts} attempts; bounds {self.bounds} too crowded"
        )

    def _is_clear(self, position: Vec2) -> bool:
        """True if `position` respects min_separation from all existing turtles."""
        if self.min_separation <= 0.0:
            return True
        min_sep_sq = self.min_separation * self.min_separation
        for state in self.turtles.values():
            if (state.pos - position).magnitude_sq() < min_sep_sq:
                return False
        return True

    def populate(self, n: int, rng: random.Random) -> list[str]:
        """Spawn `n` random targets and return their names."""
        return [self.spawn_random(rng) for _ in range(n)]

    # --- queries -----------------------------------------------------------
    def hunter_state(self) -> Pose2D:
        return self.turtles[self.hunter]

    def nearest(self) -> str | None:
        """Name of the target closest to the hunter, or None if none remain."""
        names = self.targets
        if not names:
            return None
        position = self.turtles[self.hunter].pos
        targets = [self.turtles[n].pos for n in names]
        idx = nearest_target(position, targets)
        return names[idx] if idx is not None else None

    # --- the hunt ----------------------------------------------------------
    def plan(self) -> StepResult:
        """Decide what to do this instant -- *read-only*.

        Looks at the current state, picks the nearest target, computes the
        velocity command toward it, and reports whether the hunter is already
        within collision range. It does NOT move the hunter and does NOT remove
        anything -- acting on the decision is the caller's job.

        This is the piece the real ROS node reuses verbatim: the `command`
        becomes a Twist on `cmd_vel`, and a non-None `hit` triggers a `/kill`.
        `simulate_step` is deliberately absent here -- turtlesim does the moving.
        """
        if not self.targets:
            return StepResult(Command(0.0, 0.0), None, None, done=True)

        hunter = self.turtles[self.hunter]
        target_name = self.nearest()
        goal = self.turtles[target_name].pos

        command = compute_velocity(
            hunter.pos, hunter.theta, goal, **self.control.to_kwargs()
        )
        hit = (
            target_name
            if has_collided(hunter.pos, goal, self.collision_radius)
            else None
        )
        # "done" means catching this one empties the field.
        done = hit is not None and len(self.targets) == 1
        return StepResult(command, target_name, hit, done=done)

    def step(self, dt: float) -> StepResult:
        """Advance one *offline* tick: plan, remove any caught target, then
        simulate the movement turtlesim would have done.

        The `simulate_step` call below is exactly the line that disappears on
        Linux -- there you publish `result.command` and the new pose comes back
        through the subscription instead of being computed here.
        """
        result = self.plan()

        if result.hit is not None:
            del self.turtles[result.hit]

        if result.target is not None and not result.done:
            state = self.turtles[self.hunter]
            # turtlesim will do this - mimicking the changing state of the hunter
            position, theta = simulate_step(
                state.pos, state.theta, result.command, dt
            )
            self.turtles[self.hunter] = Pose2D(position, theta)

        return result

    def run(self, dt: float, max_steps: int = 100_000) -> int:
        """Drive the full hunt to completion (offline). Returns the number of
        steps taken. Guards against a runaway loop with `max_steps`."""
        for i in range(max_steps):
            if self.step(dt).done:
                return i + 1
        raise RuntimeError(f"hunt did not finish within {max_steps} steps")
