// Pose2D tests. (python_core/tests/test_core.py has no direct Pose2D case, so
// these are authored as the spec: accessors delegate to pos, heading() is the
// unit vector along theta.) They FAIL against the stubbed heading() until filled.

#include "geometry/pose2d.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

using tracker::geometry::Pose2D;
using tracker::geometry::Vec2;

constexpr double kPi = std::numbers::pi;

TEST(Pose2D, AccessorsDelegateToPos) {
    const Pose2D p{Vec2(3.0, 4.0), 0.0};
    EXPECT_DOUBLE_EQ(p.x(), 3.0);
    EXPECT_DOUBLE_EQ(p.y(), 4.0);
}

TEST(Pose2D, ThetaDefaultsToZero) {
    const Pose2D p{Vec2(1.0, 2.0)};  // aggregate init; theta omitted
    EXPECT_DOUBLE_EQ(p.theta, 0.0);
}

TEST(Pose2D, HeadingIsUnitVectorAlongTheta) {
    const Pose2D p{Vec2(0.0, 0.0), kPi / 2};  // facing +y
    const Vec2 h = p.heading();
    EXPECT_NEAR(h.x, 0.0, 1e-12);
    EXPECT_NEAR(h.y, 1.0, 1e-12);
    EXPECT_NEAR(h.magnitude(), 1.0, 1e-12);  // it's a unit vector
}
