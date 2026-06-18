"""Run the fake turtlesim + hunter node end to end.

    uv run python -m turtle_tracker.spoof.demo
    uv run python -m turtle_tracker.spoof.demo -n 8 --seed 3
"""

from __future__ import annotations

import argparse
import asyncio
import random

from tracker_pkg.tracker_pkg.geometry.config import Config
from turtle_tracker.spoof.fake_turtlesim import FakeTurtlesim
from turtle_tracker.spoof.hunter_node import HunterNode


async def _run(n_targets: int, seed: int, dt: float) -> None:
    sim = FakeTurtlesim(dt=dt)
    node = HunterNode(sim, Config(min_separation=1.5))
    names = node.spawn_targets(n_targets, random.Random(seed))
    print(f"spawned {len(names)} targets: {names}")

    elapsed = await sim.run(until=lambda: node.done)

    print(f"caught order: {node.caught}")
    print(f"finished in {elapsed:.2f}s sim time; remaining targets: {node.world.targets}")


def main() -> None:
    parser = argparse.ArgumentParser(description="Drive the fake turtlesim with the hunter node.")
    parser.add_argument("-n", "--targets", type=int, default=6)
    parser.add_argument("--seed", type=int, default=5)
    parser.add_argument("--dt", type=float, default=0.05)
    args = parser.parse_args()
    asyncio.run(_run(args.targets, args.seed, args.dt))


if __name__ == "__main__":
    main()
