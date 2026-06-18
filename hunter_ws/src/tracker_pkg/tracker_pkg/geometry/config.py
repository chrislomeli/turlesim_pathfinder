"""Validated, loadable configuration -- the trust boundary for tuning values.

Gains, caps, radii and bounds are external-ish values that benefit from
validation (no negative gains, no zero timestep, bounds that are actually
ordered) and from loading out of a YAML file -- which is also how you'll feed
these to the ROS node as parameters.

Plain frozen dataclasses with `__post_init__` checks, rather than pydantic, so
the package carries no third-party dependency (and sidesteps the pydantic
v1-vs-v2 split in ROS apt packaging). It depends *downward* on the pure core
(`ControlParams`) and on `World`; nothing in `core/` or `world.py` imports this.
Config is parsed once at startup, then handed to plain values.
"""

from __future__ import annotations

from dataclasses import dataclass, field, fields
from pathlib import Path

import yaml

from tracker_pkg.geometry.core import ControlParams, Pose2D
from tracker_pkg.geometry.world import World


def _require(condition: bool, message: str) -> None:
    if not condition:
        raise ValueError(message)


def _as_ordered_pair(value, name: str) -> tuple[float, float]:
    """Coerce a 2-sequence to a (low, high) float tuple with low < high."""
    low, high = value
    low, high = float(low), float(high)
    _require(low < high, f"{name}: expected (low, high) with low < high, got {(low, high)}")
    return (low, high)


@dataclass(frozen=True)
class ControlConfig:
    """Tunable gains and limits for the control law. Mirrors `ControlParams`."""

    k_linear: float = 1.0        # forward-speed gain
    k_angular: float = 4.0       # turn-rate gain
    max_linear: float = 2.0      # forward-speed cap (units/s)
    max_angular: float = 6.0     # yaw-rate cap (rad/s)
    slowdown_radius: float = 1.5  # ease-in distance to target

    def __post_init__(self) -> None:
        _require(self.k_linear >= 0, f"k_linear must be >= 0, got {self.k_linear}")
        _require(self.k_angular >= 0, f"k_angular must be >= 0, got {self.k_angular}")
        _require(self.max_linear > 0, f"max_linear must be > 0, got {self.max_linear}")
        _require(self.max_angular > 0, f"max_angular must be > 0, got {self.max_angular}")
        _require(self.slowdown_radius > 0, f"slowdown_radius must be > 0, got {self.slowdown_radius}")

    def to_params(self) -> ControlParams:
        """Hand the validated values down to the pure core as a plain value."""
        return ControlParams(
            k_linear=self.k_linear,
            k_angular=self.k_angular,
            max_linear=self.max_linear,
            max_angular=self.max_angular,
            slowdown_radius=self.slowdown_radius,
        )


@dataclass(frozen=True)
class Config:
    """Top-level configuration for a hunt."""

    control: ControlConfig = field(default_factory=ControlConfig)
    hunter: str = "turtle1"               # name of the hunting turtle
    collision_radius: float = 0.5         # catch distance (units)
    arena: tuple[float, float] = (0.0, 11.088)   # (low, high) full arena extent
    bounds: tuple[float, float] = (0.5, 10.5)    # (low, high) spawn range
    min_separation: float = 0.0           # min distance between turtles (0 = off)
    dt: float = 0.05                      # control/sim timestep (s)

    def __post_init__(self) -> None:
        # frozen: assign coerced tuples through object.__setattr__
        object.__setattr__(self, "arena", _as_ordered_pair(self.arena, "arena"))
        object.__setattr__(self, "bounds", _as_ordered_pair(self.bounds, "bounds"))
        _require(self.collision_radius > 0, f"collision_radius must be > 0, got {self.collision_radius}")
        _require(self.min_separation >= 0, f"min_separation must be >= 0, got {self.min_separation}")
        _require(self.dt > 0, f"dt must be > 0, got {self.dt}")
        _require(
            self.bounds[0] >= self.arena[0] and self.bounds[1] <= self.arena[1],
            f"spawn bounds {self.bounds} must lie within arena {self.arena}",
        )

    # --- loading -----------------------------------------------------------
    @classmethod
    def from_dict(cls, data: dict) -> "Config":
        """Build from a plain dict (e.g. parsed YAML), rejecting unknown keys."""
        data = dict(data)
        control_data = data.pop("control", {}) or {}
        _reject_unknown(control_data, ControlConfig, "control")
        _reject_unknown(data, cls, "config")
        return cls(control=ControlConfig(**control_data), **data)

    @classmethod
    def from_yaml(cls, path: str | Path) -> "Config":
        """Load and validate a config from a YAML file. An empty file yields
        all-defaults; unknown keys are rejected."""
        data = yaml.safe_load(Path(path).read_text()) or {}
        return cls.from_dict(data)

    # --- wiring ------------------------------------------------------------
    def build_world(self, hunter_state: Pose2D | None = None) -> World:
        """Construct a `World` from this config -- the assembly point where
        validated values become a world."""
        return World(
            hunter=self.hunter,
            hunter_state=hunter_state,
            bounds=self.bounds,
            collision_radius=self.collision_radius,
            control=self.control.to_params(),
            min_separation=self.min_separation,
        )


def _reject_unknown(data: dict, cls, label: str) -> None:
    known = {f.name for f in fields(cls)}
    unknown = set(data) - known
    if unknown:
        raise ValueError(f"unknown {label} keys: {sorted(unknown)}")
