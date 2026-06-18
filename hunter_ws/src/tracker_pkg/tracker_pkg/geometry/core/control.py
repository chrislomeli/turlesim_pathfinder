"""The control law: given where we are and where the target is, decide how
fast to drive forward and how fast to turn.

turtlesim is a *unicycle*: it can only move along its own heading and rotate
in place. It cannot strafe sideways. So the controller must turn toward the
target while driving forward, and — crucially — it should not drive forward
at full tilt while still badly mis-aimed, or it overshoots and spirals.

The finesse here is a single term: we scale forward speed by how well we are
already facing the target (`max(0, cos(heading_error))`). Pointed straight at
it -> full speed. 90 deg off -> zero forward speed, pure rotation. Pointed
away -> also zero (we don't reverse). Speed is still "dynamic but rough":
proportional to distance, capped, and gated by alignment.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from tracker_pkg.geometry.core.vec2 import Vec2


@dataclass(frozen=True, slots=True)
class Command:
    """A velocity command in the turtle's body frame.

    Maps directly onto a ROS Twist at the `TurtleIO` boundary:
    `linear` -> twist.linear.x, `angular` -> twist.angular.z.
    """

    linear: float   # forward speed, units/s
    angular: float  # yaw rate, rad/s (positive = counter-clockwise)


@dataclass(frozen=True, slots=True)
class ControlParams:
    """The tunable knobs of the control law, bundled into one value.

    This is the precursor to the Pydantic `Config` object: same fields, but no
    validation yet. `compute_velocity` keeps these as explicit keyword args (so
    it's easy to poke at directly), and `to_kwargs()` bridges the two. The
    defaults here are kept in sync with `compute_velocity`'s signature by a test.
    """

    k_linear: float = 1.0
    k_angular: float = 4.0
    max_linear: float = 2.0
    max_angular: float = 6.0
    slowdown_radius: float = 1.5

    def to_kwargs(self) -> dict[str, float]:
        return {
            "k_linear": self.k_linear,
            "k_angular": self.k_angular,
            "max_linear": self.max_linear,
            "max_angular": self.max_angular,
            "slowdown_radius": self.slowdown_radius,
        }


def wrap_to_pi(angle: float) -> float:
    """Wrap an angle to (-pi, pi]. This is the bookkeeping that keeps a
    heading error from blowing up near the +/-pi seam."""
    return math.atan2(math.sin(angle), math.cos(angle))


def compute_velocity(
    position: Vec2,
    theta: float,
    target: Vec2,
    *,
    k_linear: float = 1.0,
    k_angular: float = 4.0,
    max_linear: float = 2.0,
    max_angular: float = 6.0,
    slowdown_radius: float = 1.5,
) -> Command:
    """Compute a body-frame velocity command toward `target`.

    Parameters
    ----------
    position, theta : where the hunter is and which way it faces (world frame).
    target          : where it wants to go (world frame).
    k_linear, k_angular : proportional gains.
    max_linear, max_angular : hard caps so a far-away target can't demand an
        absurd speed (turtlesim would clamp anyway, but we own the limit).
    slowdown_radius : inside this distance, forward speed is eased toward zero
        so the turtle arrives instead of barrelling through. Rough, not a
        full trapezoidal profile — enough to take the edge off the overshoot.

    Returns a `Command` (body-frame linear + angular velocity).
    """
    to_target = target - position
    distance = to_target.magnitude()

    # Heading error: signed angle from where we face to where the target is.
    facing = Vec2.from_angle(theta)
    heading_error = wrap_to_pi(facing.angle_to(to_target))

    # Turn proportionally to the heading error.
    angular = _clamp(k_angular * heading_error, -max_angular, max_angular)

    # Forward speed: proportional to distance, eased near the target, and
    # gated by how well we're aimed so we turn-then-go instead of spiralling.
    alignment = max(0.0, math.cos(heading_error))
    speed = k_linear * distance
    if distance < slowdown_radius:
        speed *= distance / slowdown_radius  # linear ease-in toward 0
    linear = _clamp(speed, 0.0, max_linear) * alignment

    return Command(linear=linear, angular=angular)


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))
