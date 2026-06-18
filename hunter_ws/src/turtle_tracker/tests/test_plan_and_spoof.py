"""Tests for the plan/step split and the async spoof."""

import asyncio
import random

from tracker_pkg.tracker_pkg.geometry.core import Vec2, Pose2D
from tracker_pkg.tracker_pkg.geometry.config import Config
from tracker_pkg.tracker_pkg.geometry.world import World
from turtle_tracker.spoof.fake_turtlesim import FakeTurtlesim
from turtle_tracker.spoof.hunter_node import HunterNode


# --- plan() is read-only ---------------------------------------------------
def test_plan_does_not_mutate():
    world = World(hunter_state=Pose2D(Vec2(0.0, 0.0)))
    world.spawn(Vec2(5.0, 0.0), name="t1")
    before = dict(world.turtles)

    result = world.plan()

    assert world.turtles == before          # nothing moved, nothing removed
    assert result.target == "t1"
    assert result.hit is None               # far away, no collision yet


def test_plan_detects_collision_without_removing():
    world = World(hunter_state=Pose2D(Vec2(0.0, 0.0)), collision_radius=0.5)
    world.spawn(Vec2(0.3, 0.0), name="adjacent")

    result = world.plan()

    assert result.hit == "adjacent"
    assert result.done is True              # it was the only target
    assert "adjacent" in world.turtles      # plan() left it in place


def test_plan_reports_done_when_empty():
    world = World()
    result = world.plan()
    assert result.target is None
    assert result.done is True


def test_step_still_completes_a_hunt():
    world = World()
    world.populate(4, random.Random(42))
    steps = world.run(dt=0.05)
    assert world.targets == []
    assert steps > 0


# --- the async spoof -------------------------------------------------------
def test_spoof_catches_all_targets():
    sim = FakeTurtlesim(dt=0.05)
    node = HunterNode(sim, Config(min_separation=1.0))
    names = node.spawn_targets(4, random.Random(1))

    asyncio.run(sim.run(until=lambda: node.done, max_time=120.0))

    assert node.done
    assert sorted(node.caught) == sorted(names)     # caught every target
    assert node.world.targets == []                 # node's belief is empty
    # the simulator killed them in its ground truth too (only the hunter remains)
    assert set(sim._truth) == {sim.hunter}


def test_spoof_targets_never_move():
    # Targets receive no cmd_vel, so the simulator must leave them put.
    sim = FakeTurtlesim(dt=0.05)
    node = HunterNode(sim)
    node.spawn_targets(3, random.Random(7))
    placed = {n: sim._truth[n] for n in node.world.targets}

    # advance a few ticks without letting the hunt finish
    asyncio.run(sim.run(until=lambda: False, max_time=0.5))

    for name, pose in placed.items():
        if name in sim._truth:  # not yet caught
            assert sim._truth[name] == pose
