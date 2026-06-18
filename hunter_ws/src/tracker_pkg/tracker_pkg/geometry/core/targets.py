"""Target selection and collision detection.

Both are pure geometry over positions. The hunting loop lives elsewhere; this
module just answers two questions: "which target is closest?" and "have we
hit it yet?"
"""

from __future__ import annotations

from collections.abc import Sequence

from tracker_pkg.geometry.core.vec2 import Vec2


def nearest_target(position: Vec2, targets: Sequence[Vec2]) -> int | None:
    """Index of the target closest to `position`, or None if there are none.

    Compares squared distance to avoid the per-candidate sqrt — we only need
    the ordering, not the actual distances.
    """
    best_index: int | None = None
    best_d2 = float("inf")
    for i, t in enumerate(targets):
        d2 = (t - position).magnitude_sq()
        if d2 < best_d2:
            best_d2 = d2
            best_index = i
    return best_index


def has_collided(position: Vec2, target: Vec2, radius: float) -> bool:
    """True once the hunter is within `radius` of the target.

    Uses squared distance to stay consistent with `nearest_target` and skip
    the sqrt. A radius of ~0.5 roughly matches the turtlesim sprite size.
    """
    return (target - position).magnitude_sq() <= radius * radius
