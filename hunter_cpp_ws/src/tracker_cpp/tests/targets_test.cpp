// nearest_target / has_collided tests, ported from python_core/tests/test_core.py.
// These FAIL against the stubs in src/geometry/targets.cpp — fill the bodies in.

#include "geometry/targets.hpp"

#include <gtest/gtest.h>

#include <optional>
#include <vector>

using tracker::geometry::Vec2;
using tracker::geometry::nearest_target;
using tracker::geometry::has_collided;

TEST(Targets, NearestPicksClosest) {
    const Vec2 here(0.0, 0.0);
    const std::vector<Vec2> targets{Vec2(10.0, 0.0), Vec2(2.0, 1.0), Vec2(-3.0, 4.0)};
    // std::vector converts to std::span<const Vec2> implicitly.
    const std::optional<std::size_t> idx = nearest_target(here, targets);
    ASSERT_TRUE(idx.has_value());
    EXPECT_EQ(*idx, 1u);
}

TEST(Targets, NearestOfEmptyIsNullopt) {
    const std::vector<Vec2> none;
    EXPECT_FALSE(nearest_target(Vec2(0.0, 0.0), none).has_value());
}

TEST(Targets, CollisionThreshold) {
    const Vec2 here(0.0, 0.0);
    EXPECT_TRUE(has_collided(here, Vec2(0.4, 0.0), 0.5));
    EXPECT_FALSE(has_collided(here, Vec2(0.6, 0.0), 0.5));
}
