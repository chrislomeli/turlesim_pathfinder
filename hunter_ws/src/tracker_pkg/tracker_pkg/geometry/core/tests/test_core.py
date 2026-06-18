"""Pure-core tests — no ROS, no I/O. Run with `pytest`."""

import math

import pytest

from tracker_pkg.geometry.core import (
    Vec2,
    wrap_to_pi,
    compute_velocity,
    nearest_target,
    has_collided,
    simulate_step,
)


# --- Vec2 ------------------------------------------------------------------
def test_vec2_is_immutable():
    v = Vec2(1.0, 2.0)
    with pytest.raises(Exception):
        v.x = 5.0  # frozen dataclass


def test_magnitude_and_direction():
    v = Vec2(3.0, 4.0)
    assert v.magnitude() == pytest.approx(5.0)
    assert Vec2(0.0, 1.0).direction() == pytest.approx(math.pi / 2)


def test_angle_to_is_signed():
    facing = Vec2(1.0, 0.0)
    assert facing.angle_to(Vec2(0.0, 1.0)) == pytest.approx(math.pi / 2)   # ccw +
    assert facing.angle_to(Vec2(0.0, -1.0)) == pytest.approx(-math.pi / 2)  # cw  -


def test_rotated_matches_from_angle():
    # Rotating +x by theta should equal the unit vector at theta.
    for theta in (0.1, 1.0, -2.3, math.pi):
        r = Vec2(1.0, 0.0).rotated(theta)
        u = Vec2.from_angle(theta)
        assert r.x == pytest.approx(u.x)
        assert r.y == pytest.approx(u.y)


# --- wrap_to_pi ------------------------------------------------------------
@pytest.mark.parametrize(
    "raw, expected",
    [(0.0, 0.0), (math.pi, math.pi), (-math.pi, math.pi),
     (3 * math.pi, math.pi), (1.5 * math.pi, -0.5 * math.pi)],
)
def test_wrap_to_pi(raw, expected):
    # Compare modulo 2*pi: +pi and -pi are the same rotation, and atan2 may
    # land on either at that exact seam. cos/sin equality is the honest check.
    got = wrap_to_pi(raw)
    assert math.isclose(math.cos(got), math.cos(expected), abs_tol=1e-9)
    assert math.isclose(math.sin(got), math.sin(expected), abs_tol=1e-9)
    assert -math.pi <= got <= math.pi


# --- targets ---------------------------------------------------------------
def test_nearest_target_picks_closest():
    here = Vec2(0.0, 0.0)
    targets = [Vec2(10.0, 0.0), Vec2(2.0, 1.0), Vec2(-3.0, 4.0)]
    assert nearest_target(here, targets) == 1


def test_nearest_target_empty():
    assert nearest_target(Vec2(0.0, 0.0), []) is None


def test_collision_threshold():
    here = Vec2(0.0, 0.0)
    assert has_collided(here, Vec2(0.4, 0.0), radius=0.5)
    assert not has_collided(here, Vec2(0.6, 0.0), radius=0.5)


# --- control: the anti-overshoot finesse -----------------------------------
def test_no_forward_speed_when_mis_aimed():
    # Target is directly to the left while we face +x: 90 deg off, so the
    # alignment gate should kill forward speed and leave pure rotation.
    cmd = compute_velocity(Vec2(0.0, 0.0), theta=0.0, target=Vec2(0.0, 5.0))
    assert cmd.linear == pytest.approx(0.0, abs=1e-9)
    assert cmd.angular > 0.0  # turning counter-clockwise toward it


def test_drives_forward_when_aimed():
    cmd = compute_velocity(Vec2(0.0, 0.0), theta=0.0, target=Vec2(5.0, 0.0))
    assert cmd.linear > 0.0
    assert cmd.angular == pytest.approx(0.0, abs=1e-9)


def test_speed_is_capped():
    cmd = compute_velocity(
        Vec2(0.0, 0.0), theta=0.0, target=Vec2(1000.0, 0.0), max_linear=2.0
    )
    assert cmd.linear <= 2.0 + 1e-9


# --- closed loop: it should actually arrive, not spiral --------------------
def test_closed_loop_converges():
    position = Vec2(10.0, 5.0)
    theta = 0.0
    target = Vec2(20.0, 10.0)
    dt = 0.05

    for _ in range(2000):
        cmd = compute_velocity(position, theta, target)
        position, theta = simulate_step(position, theta, cmd, dt)
        if has_collided(position, target, radius=0.2):
            break

    assert has_collided(position, target, radius=0.2), (
        f"never arrived; ended at {position.to_xy()}"
    )
