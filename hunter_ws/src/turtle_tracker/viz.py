"""Watch the hunt instead of reading coordinates.

A small matplotlib animation of a `World` running to completion: the hunter
(with a heading arrow and a fading trail) chases the nearest target, which
vanishes on contact, then re-acquires the next one.

This is a dev/inspection tool, not part of the tracking pipeline -- it imports
the world but the world knows nothing about it.

Run it:
    uv run python -m turtle_tracker.viz                     # defaults, interactive
    uv run python -m turtle_tracker.viz --config hunt.yaml   # tuned by a config file
    uv run python -m turtle_tracker.viz --save hunt.gif      # render to a gif
"""

from __future__ import annotations

import argparse
import math
import random
from dataclasses import dataclass

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

from tracker_pkg.tracker_pkg.geometry.config import Config
from tracker_pkg.tracker_pkg.geometry.world import World


# turtlesim's full arena, so the view matches the real thing.
ARENA = (0.0, 11.088)
HEADING_LEN = 0.6  # length of the hunter's heading arrow, world units


@dataclass
class Frame:
    """One rendered instant of the hunt."""

    t: float
    hx: float
    hy: float
    theta: float
    targets: dict[str, tuple[float, float]]  # remaining, name -> (x, y)
    chasing: str | None
    just_hit: str | None


def record_hunt(world: World, dt: float, max_steps: int = 100_000) -> list[Frame]:
    """Run the hunt and capture a snapshot per tick (plus the initial state).

    We precompute rather than stepping inside the draw callback so the
    animation is deterministic and works identically for show and save.
    """

    def snapshot(t: float, chasing: str | None, just_hit: str | None) -> Frame:
        hp = world.turtles[world.hunter]
        targets = {n: (world.turtles[n].x, world.turtles[n].y) for n in world.targets}
        return Frame(t, hp.x, hp.y, hp.theta, targets, chasing, just_hit)

    frames = [snapshot(0.0, world.nearest(), None)]
    t = 0.0
    for _ in range(max_steps):
        result = world.step(dt)
        t += dt
        frames.append(snapshot(t, result.target, result.hit))
        if result.done:
            break
    return frames


def animate(frames: list[Frame], bounds: tuple[float, float] = ARENA, interval_ms: int = 30):
    """Build a FuncAnimation over precomputed frames. Returns (fig, anim)."""
    fig, ax = plt.subplots(figsize=(6, 6))
    ax.set_xlim(*bounds)
    ax.set_ylim(*bounds)
    ax.set_aspect("equal")
    ax.set_title("turtle hunt")
    ax.grid(True, alpha=0.2)

    # Artists we update each frame.
    (trail_line,) = ax.plot([], [], "-", color="tab:blue", alpha=0.35, lw=1)
    (hunter_dot,) = ax.plot([], [], "o", color="tab:blue", ms=12, label="hunter")
    (heading_line,) = ax.plot([], [], "-", color="tab:blue", lw=2)
    target_scatter = ax.scatter([], [], s=120, color="tab:red", marker="*", label="targets")
    status = ax.text(0.02, 0.98, "", transform=ax.transAxes, va="top", fontsize=9,
                     family="monospace")
    ax.legend(loc="upper right", fontsize=8)

    trail_x: list[float] = []
    trail_y: list[float] = []

    def update(i: int):
        f = frames[i]
        trail_x.append(f.hx)
        trail_y.append(f.hy)
        trail_line.set_data(trail_x, trail_y)

        hunter_dot.set_data([f.hx], [f.hy])
        heading_line.set_data(
            [f.hx, f.hx + HEADING_LEN * math.cos(f.theta)],
            [f.hy, f.hy + HEADING_LEN * math.sin(f.theta)],
        )

        # set_offsets needs an (N, 2) array; an empty list is 1-D and errors.
        offsets = np.array(list(f.targets.values()), dtype=float).reshape(-1, 2)
        target_scatter.set_offsets(offsets)

        note = f" -> HIT {f.just_hit}!" if f.just_hit else ""
        status.set_text(
            f"t={f.t:5.2f}s  remaining={len(f.targets)}  "
            f"chasing={f.chasing or '-'}{note}"
        )
        return trail_line, hunter_dot, heading_line, target_scatter, status

    anim = FuncAnimation(fig, update, frames=len(frames), interval=interval_ms,
                         blit=False, repeat=False)
    return fig, anim


def build_world(config: Config, n_targets: int, seed: int) -> World:
    """A `World` tuned by `config`, populated with `n_targets` random turtles.

    The config supplies the hunt's physics (gains, caps, collision radius,
    spawn bounds, dt); `n_targets`/`seed` are visualization choices, so they
    stay as CLI args rather than living in the config file.
    """
    world = config.build_world()
    world.populate(n_targets, random.Random(seed))
    return world


def main() -> None:
    parser = argparse.ArgumentParser(description="Visualize a turtle hunt.")
    parser.add_argument("-n", "--targets", type=int, default=6, help="number of targets")
    parser.add_argument("--seed", type=int, default=7, help="spawn RNG seed")
    parser.add_argument("--config", metavar="PATH", help="YAML config file (defaults if omitted)")
    parser.add_argument("--save", metavar="PATH", help="write a gif here instead of showing")
    args = parser.parse_args()

    config = Config.from_yaml(args.config) if args.config else Config()
    world = build_world(config, args.targets, args.seed)
    frames = record_hunt(world, config.dt)
    fig, anim = animate(frames, bounds=config.arena)

    if args.save:
        anim.save(args.save, writer=PillowWriter(fps=30))
        print(f"wrote {args.save} ({len(frames)} frames)")
    else:
        plt.show()


if __name__ == "__main__":
    main()
