"""Tests for the boundary (adapter) and the world map / hunt."""

import inspect
import random

import pytest

from tracker_pkg.tracker_pkg.geometry.core import Vec2, Pose2D, Command, ControlParams, compute_velocity
from turtle_tracker.messages import Pose, Twist
from turtle_tracker.adapter import pose_to_state, state_to_pose, command_to_twist
from tracker_pkg.tracker_pkg.geometry.world import World, DEFAULT_BOUNDS


# --- adapter ---------------------------------------------------------------
def test_pose_to_state_round_trip():
    pose = Pose(x=3.0, y=4.0, theta=1.2, linear_velocity=9.0)
    state = pose_to_state(pose)
    assert isinstance(state, Pose2D)
    assert state.pos.to_xy() == (3.0, 4.0)
    assert state.theta == 1.2
    # state_to_pose is the inverse (modulo the dropped velocity fields)
    back = state_to_pose(state)
    assert (back.x, back.y, back.theta) == (3.0, 4.0, 1.2)


def test_command_to_twist_maps_unicycle_axes():
    twist = command_to_twist(Command(linear=2.0, angular=-0.5))
    assert twist.linear.x == 2.0
    assert twist.angular.z == -0.5
    # everything else stays zero -- a unicycle has no other axes
    assert twist.linear.y == twist.linear.z == 0.0
    assert twist.angular.x == twist.angular.y == 0.0


def test_command_to_twist_fills_in_place():
    t = Twist()
    returned = command_to_twist(Command(1.0, 1.0), t)
    assert returned is t  # reused the message we handed in


# --- ControlParams stays in sync with compute_velocity ---------------------
def test_control_params_defaults_match_compute_velocity():
    sig = inspect.signature(compute_velocity)
    defaults = ControlParams().to_kwargs()
    for name, value in defaults.items():
        assert sig.parameters[name].default == value, f"drift in {name}"


# --- world: population -----------------------------------------------------
def test_spawn_random_stays_in_bounds():
    rng = random.Random(0)
    world = World()
    world.populate(50, rng)
    lo, hi = DEFAULT_BOUNDS
    for name in world.targets:
        state = world.turtles[name]
        assert lo <= state.x <= hi
        assert lo <= state.y <= hi


def test_hunter_is_not_a_target():
    world = World(hunter="turtle1")
    world.populate(3, random.Random(1))
    assert "turtle1" not in world.targets
    assert len(world.targets) == 3


# --- world: hunt logic -----------------------------------------------------
def test_nearest_picks_closest_target():
    world = World(hunter_state=Pose2D(Vec2(0.0, 0.0)))
    world.spawn(Vec2(9.0, 0.0), name="far")
    world.spawn(Vec2(1.0, 1.0), name="near")
    assert world.nearest() == "near"


def test_step_removes_target_on_collision():
    world = World(hunter_state=Pose2D(Vec2(0.0, 0.0)), collision_radius=0.5)
    world.spawn(Vec2(0.3, 0.0), name="adjacent")  # already within radius
    result = world.step(dt=0.05)
    assert result.hit == "adjacent"
    assert "adjacent" not in world.turtles
    assert result.done is True


def test_min_separation_keeps_turtles_apart():
    rng = random.Random(3)
    sep = 1.5
    world = World(hunter_state=Pose2D(Vec2(5.5, 5.5)), min_separation=sep)
    world.populate(8, rng)

    # Every pair of turtles (hunter included) is at least `sep` apart.
    positions = [s.pos for s in world.turtles.values()]
    for i in range(len(positions)):
        for j in range(i + 1, len(positions)):
            assert (positions[i] - positions[j]).magnitude() >= sep - 1e-9


def test_spawn_random_raises_when_too_crowded():
    # A tiny box that can't fit two turtles 5 apart -> rejection sampling fails.
    rng = random.Random(0)
    world = World(bounds=(0.0, 1.0), min_separation=5.0)
    with pytest.raises(RuntimeError):
        world.populate(2, rng)


def test_full_hunt_clears_every_target():
    rng = random.Random(42)
    world = World()
    names = world.populate(4, rng)
    steps = world.run(dt=0.05)
    assert world.targets == []          # all turtles caught
    assert steps > 0
    # hunter state is still tracked under its own name
    assert world.hunter in world.turtles
    assert set(names).isdisjoint(world.turtles)
