// Vec2 tests, ported from tracker_pkg/geometry/tests/test_core.py.
//
// GoogleTest cheat-sheet (the pytest -> gtest translation):
//   def test_foo():            ->  TEST(SuiteName, CaseName) { ... }
//   assert a == b              ->  EXPECT_EQ(a, b);   (exact)
//   assert a == approx(b)      ->  EXPECT_DOUBLE_EQ(a, b);  (within ~4 ULPs)
//   assert abs(a-b) < tol      ->  EXPECT_NEAR(a, b, tol);
//   pytest.raises(Exception)   ->  EXPECT_THROW(stmt, ExceptionType);
// EXPECT_* records a failure but keeps going; ASSERT_* stops the test. The
// gtest_main we linked provides main(), so there's nothing to wire up here.

#include "geometry/vec2.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <numbers>  // C++20: std::numbers::pi — no more hand-rolled M_PI

using tracker::geometry::Vec2;
constexpr double kPi = std::numbers::pi;

// --- magnitude / direction --------------------------------------------------
TEST(Vec2, MagnitudeAndDirection) {
    const Vec2 v(3.0, 4.0);
    EXPECT_DOUBLE_EQ(v.magnitude(), 5.0);            // 3-4-5 triangle
    EXPECT_DOUBLE_EQ(Vec2(0.0, 1.0).direction(), kPi / 2);
}

// --- angle_to is signed -----------------------------------------------------
TEST(Vec2, AngleToIsSigned) {
    const Vec2 facing(1.0, 0.0);
    EXPECT_DOUBLE_EQ(facing.angle_to(Vec2(0.0, 1.0)), kPi / 2);    // ccw is +
    EXPECT_DOUBLE_EQ(facing.angle_to(Vec2(0.0, -1.0)), -kPi / 2);  // cw  is -
}

// --- rotated matches from_angle ---------------------------------------------
TEST(Vec2, RotatedMatchesFromAngle) {
    // Rotating +x by theta should equal the unit vector at theta.
    for (const double theta : {0.1, 1.0, -2.3, kPi}) {
        const Vec2 r = Vec2(1.0, 0.0).rotated(theta);
        const Vec2 u = Vec2::from_angle(theta);
        EXPECT_NEAR(r.x, u.x, 1e-12);
        EXPECT_NEAR(r.y, u.y, 1e-12);
    }
}

// --- normalize rejects the zero vector --------------------------------------
// (The Python "frozen is immutable" test has no C++ equivalent — immutability
// here is enforced at compile time by const methods, not at runtime. So we test
// the other guard instead: normalizing a zero-length vector must throw.)
TEST(Vec2, NormalizeZeroThrows) {
    EXPECT_THROW(Vec2(0.0, 0.0).normalized(), std::invalid_argument);

    const Vec2 n = Vec2(3.0, 0.0).normalized();
    EXPECT_DOUBLE_EQ(n.x, 1.0);
    EXPECT_DOUBLE_EQ(n.y, 0.0);
}

// --- edge cases / error handling --------------------------------------------

// operator/ guards the zero divisor the same way normalized() does, so a stray
// 0.0 throws instead of silently producing inf/nan that poisons downstream math.
TEST(Vec2, DivideByZeroThrows) {
    EXPECT_THROW(Vec2(1.0, 2.0) / 0.0, std::invalid_argument);

    const Vec2 q = Vec2(2.0, 4.0) / 2.0;  // normal division still works
    EXPECT_DOUBLE_EQ(q.x, 1.0);
    EXPECT_DOUBLE_EQ(q.y, 2.0);
}

// magnitude_sq() must be the cheap (sqrt-free) path AND numerically correct:
// |(3,4)|^2 == 25, and it should equal magnitude() squared.
TEST(Vec2, MagnitudeSqIsSumOfSquares) {
    const Vec2 v(3.0, 4.0);
    EXPECT_DOUBLE_EQ(v.magnitude_sq(), 25.0);
    EXPECT_DOUBLE_EQ(v.magnitude_sq(), v.magnitude() * v.magnitude());
}

// Locks the documented convention: the zero vector has no heading, and we
// define that as 0.0 (atan2(0,0) == 0) rather than throwing.
TEST(Vec2, DirectionOfZeroVectorIsZero) {
    EXPECT_DOUBLE_EQ(Vec2(0.0, 0.0).direction(), 0.0);
}

// angle_to should be 0 for same-direction vectors and ±pi for opposite ones —
// the boundary cases the existing perpendicular test doesn't cover.
TEST(Vec2, AngleToParallelAndAntiparallel) {
    const Vec2 facing(1.0, 0.0);
    EXPECT_DOUBLE_EQ(facing.angle_to(Vec2(2.0, 0.0)), 0.0);            // same dir
    EXPECT_DOUBLE_EQ(std::abs(facing.angle_to(Vec2(-3.0, 0.0))), kPi);  // opposite
}

// --- the house error-handling pattern, demonstrated -------------------------
// How callers are meant to use these methods inside larger expressions: wrap the
// whole *operation* in one try/catch at a sensible boundary (here, "compute one
// response"), not every sub-call. A throw from ANY nested call unwinds to this
// single handler, so the call site stays a clean one-liner and the error can be
// neither silently swallowed nor laundered into a plausible-but-wrong number.
namespace {
    // Stand-in for a real boundary routine: composes several Vec2 ops in one
    // nested expression, exactly the shape that worried us. Returns a finite
    // result on success, or a caller-supplied fallback if anything threw.
    double safe_response(const Vec2& a, const Vec2& b, double fallback) {
        try {
            // a.normalized() and (a - b) / scale can each throw; one handler covers all.
            const double scale = a.dot(b);                 // could be 0.0...
            const Vec2   step  = (a - b) / scale;          // ...which makes this throw
            const double result = step.magnitude() + a.normalized().direction();

            // Backstop for any non-throwing precondition path that slipped an
            // inf/nan through: refuse to hand a non-finite value to the caller.
            if (!std::isfinite(result)) {
                throw std::runtime_error("non-finite response");
            }
            return result;
        } catch (const std::exception& e) {
            // Real code would log e.what() here; the point is we recover
            // deliberately instead of propagating a poisoned value.
            (void)e;
            return fallback;
        }
    }
}  // namespace

TEST(Vec2, BoundaryRecoveryReturnsFallbackOnError) {
    // a.dot(b) == 0 (perpendicular) -> division by zero inside -> handler fires.
    const double r = safe_response(Vec2(1.0, 0.0), Vec2(0.0, 1.0), /*fallback=*/-1.0);
    EXPECT_DOUBLE_EQ(r, -1.0);
}

TEST(Vec2, BoundaryRecoveryReturnsFiniteOnSuccess) {
    // Non-perpendicular inputs: nothing throws, result is finite, no fallback.
    const double r = safe_response(Vec2(2.0, 1.0), Vec2(1.0, 3.0), /*fallback=*/-1.0);
    EXPECT_TRUE(std::isfinite(r));
    EXPECT_NE(r, -1.0);
}
