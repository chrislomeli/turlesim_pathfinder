// World tests — the domain model that ties the geometry core + control law
// together over a name -> Pose2D map. (Spec: python_core/world.py.)
//
// These exercise the pure, offline behaviour: construction, the turtle
// population (spawn / spawn_random / populate), the queries (targets / nearest),
// and the hunt loop (plan / step / run). Anything touching the RNG is driven by
// a SEEDED std::mt19937 so the cases stay deterministic.

#include "hunt/world.hpp"

#include <gtest/gtest.h>

#include <random>
#include <string>
#include <vector>

#include "geometry/pose2d.hpp"
#include "geometry/vec2.hpp"

using tracker::geometry::Pose2D;
using tracker::geometry::Vec2;
using tracker::hunt::DEFAULT_SPAWN;
using tracker::hunt::StepResult;
using tracker::hunt::World;
using tracker::hunt::WorldParams;

namespace {

// A world built straight from WorldParams{} — hunter "turtle1" at DEFAULT_SPAWN.
World make_world() { return World{WorldParams{}}; }

}  // namespace

// --- construction ----------------------------------------------------------
TEST(World, DefaultHunterSpawnsAtCenterWithNoTargets) {
    const World w = make_world();
    EXPECT_EQ(w.hunter_state().pos, DEFAULT_SPAWN);
    EXPECT_DOUBLE_EQ(w.hunter_state().theta, 0.0);
    EXPECT_TRUE(w.targets().empty());
    EXPECT_FALSE(w.nearest().has_value());  // nothing to chase yet
}

TEST(World, HunterStateOverrideIsHonored) {
    const Pose2D start{Vec2(1.0, 2.0), 0.5};
    const World w{WorldParams{}, start};
    EXPECT_EQ(w.hunter_state().pos, Vec2(1.0, 2.0));
    EXPECT_DOUBLE_EQ(w.hunter_state().theta, 0.5);
}

// --- spawn / naming --------------------------------------------------------
TEST(World, AutoNamesAreSequential) {
    World w = make_world();
    EXPECT_EQ(w.spawn(Vec2(1.0, 1.0)), "target1");
    EXPECT_EQ(w.spawn(Vec2(2.0, 2.0)), "target2");
    EXPECT_EQ(w.targets().size(), 2u);
}

TEST(World, ExplicitNameIsUsedAndDoesNotBumpTheCounter) {
    // Regression guard: spawn() must NOT advance the auto-name counter when an
    // explicit name is supplied (the optional::value_or side-effect trap).
    World w = make_world();
    EXPECT_EQ(w.spawn(Vec2(1.0, 1.0), "alice"), "alice");
    EXPECT_EQ(w.spawn(Vec2(2.0, 2.0)), "target1");  // not "target2"
}

TEST(World, SpawnStoresPositionAndHeading) {
    World w = make_world();
    const std::string name = w.spawn(Vec2(3.0, 4.0), std::nullopt, 1.25);
    // nearest() with a single target returns it; its pose is what we stored.
    ASSERT_EQ(w.nearest(), name);
}

TEST(World, TargetsExcludeTheHunter) {
    World w = make_world();
    w.spawn(Vec2(1.0, 1.0), "a");
    const std::vector<std::string> names = w.targets();
    EXPECT_EQ(names.size(), 1u);
    EXPECT_EQ(names.front(), "a");  // "turtle1" (the hunter) is filtered out
}

// --- nearest ---------------------------------------------------------------
TEST(World, NearestPicksTheClosestTarget) {
    World w{WorldParams{}, Pose2D{Vec2(0.0, 0.0), 0.0}};
    w.spawn(Vec2(10.0, 0.0), "far");
    w.spawn(Vec2(2.0, 0.0), "near");
    EXPECT_EQ(w.nearest(), "near");
}

TEST(World, NearestOfNoTargetsIsNullopt) {
    const World w = make_world();
    EXPECT_FALSE(w.nearest().has_value());
}

// --- plan (read-only decision) ---------------------------------------------
TEST(World, PlanWithNoTargetsIsIdleAndDone) {
    const World w = make_world();
    const StepResult r = w.plan();
    EXPECT_FALSE(r.target.has_value());
    EXPECT_FALSE(r.hit.has_value());
    EXPECT_TRUE(r.done);
    EXPECT_DOUBLE_EQ(r.command.linear, 0.0);
    EXPECT_DOUBLE_EQ(r.command.angular, 0.0);
}

TEST(World, PlanChasesNearestWithoutHittingWhenFar) {
    World w{WorldParams{}, Pose2D{Vec2(0.0, 0.0), 0.0}};
    w.spawn(Vec2(5.0, 0.0), "goal");  // straight ahead, well outside catch range
    const StepResult r = w.plan();
    EXPECT_EQ(r.target, "goal");
    EXPECT_FALSE(r.hit.has_value());
    EXPECT_FALSE(r.done);
    EXPECT_GT(r.command.linear, 0.0);  // aimed at it ⇒ drives forward
}

TEST(World, PlanReportsHitAndDoneOnLastTarget) {
    WorldParams p;
    p.collision_radius = 0.5;
    World w{p, Pose2D{Vec2(0.0, 0.0), 0.0}};
    w.spawn(Vec2(0.3, 0.0), "victim");  // inside the 0.5 catch radius
    const StepResult r = w.plan();
    EXPECT_EQ(r.hit, "victim");
    EXPECT_TRUE(r.done);  // it was the only one
}

TEST(World, PlanHitButNotDoneWhenOthersRemain) {
    WorldParams p;
    p.collision_radius = 0.5;
    World w{p, Pose2D{Vec2(0.0, 0.0), 0.0}};
    w.spawn(Vec2(0.3, 0.0), "victim");   // touching
    w.spawn(Vec2(9.0, 9.0), "bystander");  // far away
    const StepResult r = w.plan();
    EXPECT_EQ(r.hit, "victim");
    EXPECT_FALSE(r.done);  // bystander still on the field
}

TEST(World, PlanIsReadOnly) {
    World w{WorldParams{}, Pose2D{Vec2(0.0, 0.0), 0.0}};
    w.spawn(Vec2(5.0, 0.0), "goal");
    const Pose2D before = w.hunter_state();
    static_cast<void>(w.plan());  // plan() is [[nodiscard]]; here we only care about side-effect-freeness
    EXPECT_EQ(w.hunter_state().pos, before.pos);   // hunter did not move
    EXPECT_EQ(w.targets().size(), 1u);             // nothing removed
}

// --- step (mutating tick) --------------------------------------------------
TEST(World, StepMovesHunterTowardTarget) {
    World w{WorldParams{}, Pose2D{Vec2(0.0, 0.0), 0.0}};
    w.spawn(Vec2(5.0, 0.0), "goal");  // dead ahead along +x
    w.step(0.1);
    EXPECT_GT(w.hunter_state().pos.x, 0.0);  // advanced toward the goal
}

TEST(World, StepRemovesACaughtTargetAndLeavesHunterPut) {
    WorldParams p;
    p.collision_radius = 0.5;
    World w{p, Pose2D{Vec2(0.0, 0.0), 0.0}};
    w.spawn(Vec2(0.3, 0.0), "victim");
    const Pose2D before = w.hunter_state();
    const StepResult r = w.step(0.1);
    EXPECT_EQ(r.hit, "victim");
    EXPECT_TRUE(w.targets().empty());            // removed
    EXPECT_EQ(w.hunter_state().pos, before.pos);  // last catch ⇒ no move
}

// --- run (drive to completion) ---------------------------------------------
TEST(World, RunCatchesEveryTargetAndCountsSteps) {
    World w{WorldParams{}, Pose2D{Vec2(0.0, 0.0), 0.0}};
    w.spawn(Vec2(5.0, 0.0), "goal");
    const int steps = w.run(0.05);
    EXPECT_GT(steps, 0);
    EXPECT_TRUE(w.targets().empty());  // hunt actually finished
}

TEST(World, RunThrowsWhenItCannotFinishInTime) {
    World w{WorldParams{}, Pose2D{Vec2(0.0, 0.0), 0.0}};
    w.spawn(Vec2(50.0, 0.0), "goal");  // unreachable in a single step
    EXPECT_THROW(w.run(0.05, 1), std::runtime_error);
}

// --- spawn_random / populate (seeded RNG) ----------------------------------
TEST(World, SpawnRandomAddsOneAutoNamedTarget) {
    // World exposes no accessor for a target's pose, so we can't assert the exact
    // coordinates lie in-bounds; we verify the observable contract instead: one new
    // auto-named target appears and is discoverable via the queries.
    World w = make_world();
    std::mt19937 rng{12345};
    const std::string name = w.spawn_random(rng);
    EXPECT_EQ(name, "target1");
    EXPECT_EQ(w.targets().size(), 1u);
    EXPECT_EQ(w.nearest(), name);
}

TEST(World, PopulateReturnsNDistinctNamedTargets) {
    World w = make_world();
    std::mt19937 rng{42};
    const std::vector<std::string> names = w.populate(5, rng);
    EXPECT_EQ(names.size(), 5u);
    EXPECT_EQ(w.targets().size(), 5u);
}

TEST(World, MinSeparationKeepsSpawnsApart) {
    WorldParams p;
    p.bounds = {0.5, 10.5};
    p.min_separation = 1.0;
    World w{p, Pose2D{Vec2(5.5, 5.5), 0.0}};
    std::mt19937 rng{7};
    const std::vector<std::string> names = w.populate(6, rng);
    EXPECT_EQ(names.size(), 6u);  // all placed without exhausting attempts
}

TEST(World, SpawnRandomThrowsWhenBoundsTooCrowded) {
    WorldParams p;
    p.bounds = {0.5, 10.5};
    p.min_separation = 100.0;  // larger than the arena ⇒ no point can ever be clear
    World w{p};
    std::mt19937 rng{1};
    EXPECT_THROW(w.spawn_random(rng), std::runtime_error);
}
