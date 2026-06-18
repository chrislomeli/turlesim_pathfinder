"""Run the offline fake turtlesim + hunter end to end (no ROS).

    python -m tracker_pkg.sim.demo
    python -m tracker_pkg.sim.demo -n 8 --seed 3
"""

from __future__ import annotations

import argparse
import asyncio
import random

from tracker_pkg.geometry.config import Config
from tracker_pkg.hunter import Hunter
from tracker_pkg.sim.sim_turtle_io import SimTurtleIO


async def _run(n_targets: int, seed: int, dt: float) -> None:
    sim = SimTurtleIO(dt=dt)
    hunter = Hunter(sim, Config(min_separation=1.5))
    names = hunter.spawn_targets(n_targets, random.Random(seed))
    print(f"spawned {len(names)} targets: {names}")

    elapsed = await sim.run(until=lambda: hunter.done)

    print(f"caught order: {hunter.caught}")
    print(f"finished in {elapsed:.2f}s sim time; remaining: {hunter.world.targets}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Drive the fake turtlesim with the hunter.")
    parser.add_argument("-n", "--targets", type=int, default=6)
    parser.add_argument("--seed", type=int, default=5)
    parser.add_argument("--dt", type=float, default=0.05)
    args = parser.parse_args()
    asyncio.run(_run(args.targets, args.seed, args.dt))


if __name__ == "__main__":
    main()
