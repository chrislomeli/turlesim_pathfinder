// simulate_step tests + the closed-loop convergence test, ported from
// python_core/tests/test_core.py. The two unit cases target simulate_step alone;
// ClosedLoopConverges is the capstone integration test — it only passes once
// simulate_step, Pose2D::heading, has_collided, AND compute_velocity all work.

#include "geometry/kinematics.hpp"

#include <gtest/gtest.h>

#include "control/controller.hpp"  // Controller, compute_velocity
#include "geometry/targets.hpp"    // has_collided

using tracker::control::Command;
using tracker::control::Controller;
using tracker::geometry::Pose2D;
using tracker::geometry::Vec2;
using tracker::geometry::has_collided;
using tracker::geometry::simulate_step;

// --- simulate_step in isolation --------------------------------------------
TEST(Kinematics, MovesAlongHeading) {
    // Facing +x, drive forward 1 unit/s for 0.5 s -> +0.5 in x, no turn.
    const Pose2D next = simulate_step(Pose2D{Vec2(0.0, 0.0), 0.0}, Command{1.0, 0.0}, 0.5);
    EXPECT_NEAR(next.x(), 0.5, 1e-12);
    EXPECT_NEAR(next.y(), 0.0, 1e-12);
    EXPECT_NEAR(next.theta, 0.0, 1e-12);
}

TEST(Kinematics, RotatesInPlace) {
    // Pure angular command -> heading advances, position unchanged.
    const Pose2D next = simulate_step(Pose2D{Vec2(2.0, 3.0), 0.0}, Command{0.0, 1.0}, 0.5);
    EXPECT_NEAR(next.x(), 2.0, 1e-12);
    EXPECT_NEAR(next.y(), 3.0, 1e-12);
    EXPECT_NEAR(next.theta, 0.5, 1e-12);  // 0 + 1.0 rad/s * 0.5 s
}

// --- closed loop: it should actually arrive, not spiral --------------------
TEST(Kinematics, ClosedLoopConverges) {
    const Controller ctrl;
    Pose2D pose{Vec2(10.0, 5.0), 0.0};
    const Vec2 target(20.0, 10.0);
    const double dt = 0.05;

    bool arrived = false;
    for (int i = 0; i < 2000; ++i) {
        const Command cmd = ctrl.compute_velocity(pose.pos, pose.theta, target);
        pose = simulate_step(pose, cmd, dt);
        if (has_collided(pose.pos, target, 0.2)) {
            arrived = true;
            break;
        }
    }
    EXPECT_TRUE(arrived);  // never arrived -> the controller is spiraling
}
