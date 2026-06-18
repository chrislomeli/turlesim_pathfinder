"""A small, immutable 2D vector.

This is the workhorse value of the tracking core, so it is deliberately
cheap: a frozen dataclass of two floats. Frozen means it is hashable and
safe to share (every operation returns a *new* Vec2 rather than mutating),
which is exactly what you want for a value type.

numpy is kept one method away (`.array` / `from_array`) so the linear-algebra
operations — and later, rotation matrices — can drop into numpy when that is
the clearer way to express the math, without paying array-construction cost
on every `+`/`-`.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True, slots=True)
class Vec2:
    x: float
    y: float

    # --- conversions -------------------------------------------------------
    @classmethod
    def from_array(cls, a) -> "Vec2":
        """Build a Vec2 from anything indexable/iterable of length 2."""
        return cls(float(a[0]), float(a[1]))

    @classmethod
    def from_angle(cls, theta: float, length: float = 1.0) -> "Vec2":
        """Unit (or `length`-long) vector pointing along `theta` radians."""
        return cls(math.cos(theta) * length, math.sin(theta) * length)

    @property
    def array(self) -> np.ndarray:
        """numpy view for linear-algebra work (e.g. `R @ v.array`)."""
        return np.array([self.x, self.y], dtype=float)

    def to_xy(self) -> tuple[float, float]:
        return self.x, self.y

    # --- magnitude / direction --------------------------------------------
    def magnitude(self) -> float:
        return math.hypot(self.x, self.y)

    def magnitude_sq(self) -> float:
        """Squared magnitude — use when you only need to *compare* lengths
        (e.g. nearest target), to skip the sqrt."""
        return self.x * self.x + self.y * self.y

    def direction(self) -> float:
        """Heading of this vector in radians, in (-pi, pi]."""
        return math.atan2(self.y, self.x)

    def normalize(self) -> "Vec2":
        m = self.magnitude()
        if m == 0.0:
            raise ValueError("cannot normalize a zero-length vector")
        return Vec2(self.x / m, self.y / m)

    # --- products ----------------------------------------------------------
    def dot(self, other: "Vec2") -> float:
        return self.x * other.x + self.y * other.y

    def cross(self, other: "Vec2") -> float:
        """2D scalar cross product (z-component of the 3D cross). Its sign
        tells you which way `other` is rotated relative to `self`."""
        return self.x * other.y - self.y * other.x

    def angle_to(self, other: "Vec2") -> float:
        """Signed angle from `self` to `other`, in (-pi, pi].

        Positive = `other` is counter-clockwise from `self`. Uses atan2 of
        (cross, dot) so it is well-conditioned across the full circle.
        """
        return math.atan2(self.cross(other), self.dot(other))

    def rotated(self, theta: float) -> "Vec2":
        """This vector rotated by `theta` radians (counter-clockwise)."""
        c, s = math.cos(theta), math.sin(theta)
        return Vec2(c * self.x - s * self.y, s * self.x + c * self.y)

    # --- operators ---------------------------------------------------------
    def __add__(self, other: "Vec2") -> "Vec2":
        return Vec2(self.x + other.x, self.y + other.y)

    def __sub__(self, other: "Vec2") -> "Vec2":
        return Vec2(self.x - other.x, self.y - other.y)

    def __mul__(self, scalar: float) -> "Vec2":
        return Vec2(self.x * scalar, self.y * scalar)

    __rmul__ = __mul__

    def __truediv__(self, scalar: float) -> "Vec2":
        return Vec2(self.x / scalar, self.y / scalar)

    def __neg__(self) -> "Vec2":
        return Vec2(-self.x, -self.y)
