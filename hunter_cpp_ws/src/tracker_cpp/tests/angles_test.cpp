// wrap_to_pi tests, ported from python_core/tests/test_core.py.
// (Moved here from control_test.cpp when wrap_to_pi was rehomed into geometry.)

#include "geometry/angles.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>

using tracker::geometry::wrap_to_pi;

constexpr double kPi = std::numbers::pi;

// Compare modulo 2*pi: +pi and -pi are the same rotation and atan2 may land on
// either at that seam, so cos/sin equality is the honest check.
TEST(Angles, WrapToPi) {
    struct Case { double raw; double expected; };
    for (const Case c : {Case{0.0, 0.0}, Case{kPi, kPi}, Case{-kPi, kPi},
                         Case{3 * kPi, kPi}, Case{1.5 * kPi, -0.5 * kPi}}) {
        const double got = wrap_to_pi(c.raw);
        EXPECT_NEAR(std::cos(got), std::cos(c.expected), 1e-9);
        EXPECT_NEAR(std::sin(got), std::sin(c.expected), 1e-9);
        EXPECT_LE(got, kPi);
        EXPECT_GE(got, -kPi);
    }
}
