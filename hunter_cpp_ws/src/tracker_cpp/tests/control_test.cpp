// Controller tests, ported from python_core/tests/test_core.py.
// (wrap_to_pi's test moved to angles_test.cpp when it was rehomed into geometry.)

#include "control/controller.hpp"

#include <gtest/gtest.h>

using tracker::control::Command;
using tracker::control::Controller;
using tracker::geometry::Vec2;

// --- control: the anti-overshoot finesse ------------------------------------
// Target is 90 deg to the left while we face +x: the alignment gate should kill
// forward speed and leave pure rotation.
TEST(Control, NoForwardSpeedWhenMisAimed) {
    const Controller ctrl;  // default params
    const Command cmd = ctrl.compute_velocity(Vec2(0.0, 0.0), 0.0, Vec2(0.0, 5.0));
    EXPECT_NEAR(cmd.linear, 0.0, 1e-9);
    EXPECT_GT(cmd.angular, 0.0);  // turning counter-clockwise toward it
}

TEST(Control, DrivesForwardWhenAimed) {
    const Controller ctrl;
    const Command cmd = ctrl.compute_velocity(Vec2(0.0, 0.0), 0.0, Vec2(5.0, 0.0));
    EXPECT_GT(cmd.linear, 0.0);
    EXPECT_NEAR(cmd.angular, 0.0, 1e-9);
}

TEST(Control, SpeedIsCapped) {
    const Controller ctrl;  // default max_linear == 2.0
    const Command cmd = ctrl.compute_velocity(Vec2(0.0, 0.0), 0.0, Vec2(1000.0, 0.0));
    EXPECT_LE(cmd.linear, 2.0 + 1e-9);
}
