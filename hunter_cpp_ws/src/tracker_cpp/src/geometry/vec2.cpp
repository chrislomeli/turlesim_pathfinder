// Definitions for the Vec2 methods declared in vec2.hpp.
//
// The contract (signatures, what each method means) is in vec2.hpp — read it as
// your spec. The split habit: .hpp = what exists, .cpp = how it works.
//
// Note on noexcept: it is part of the function's type, so every definition here
// must carry the SAME exception spec as its declaration in the header. The two
// that can throw (normalized, operator/) deliberately omit noexcept.

#include "geometry/vec2.hpp"

#include <cmath>      // std::hypot, std::cos, std::sin, std::atan2
#include <stdexcept>  // std::invalid_argument — for the zero-vector guards

namespace tracker::geometry {
    // `Vec2::` qualifies each definition so the compiler knows it belongs to the
    // class declared in the header. Defaults (e.g. length = 1.0) stay in the .hpp
    // and must NOT be repeated here.

    Vec2 Vec2::from_angle(double theta, double length) noexcept {
        return Vec2{std::cos(theta) * length, std::sin(theta) * length};
    }

    double Vec2::magnitude() const noexcept {
        return std::hypot(x, y);
    }

    double Vec2::magnitude_sq() const noexcept {
        // The whole point of this method is to AVOID the sqrt that magnitude()
        // pays for, so compute the sum of squares directly. (Calling hypot here
        // and squaring it back would be slower than magnitude() — the opposite
        // of the intent.)
        return x * x + y * y;
    }

    double Vec2::direction() const noexcept {
        // std::atan2 takes (y, x) — y first — so +x axis is 0 and +y axis is +pi/2.
        // Convention: the zero vector returns 0.0 (atan2(0,0) is defined as 0).
        return std::atan2(y, x);
    }

    Vec2 Vec2::normalized() const {
        const double m = magnitude();
        if (m == 0.0) {
            throw std::invalid_argument("cannot normalize zero-length vector");
        }
        return Vec2{x / m, y / m};
    }

    double Vec2::dot(const Vec2 &other) const noexcept {
        return x * other.x + y * other.y;
    }

    double Vec2::cross(const Vec2 &other) const noexcept {
        return x * other.y - y * other.x;
    }

    double Vec2::angle_to(const Vec2 &other) const noexcept {
        return std::atan2(cross(other), dot(other));
    }

    Vec2 Vec2::rotated(double theta) const noexcept {
        const double c = std::cos(theta);
        const double s = std::sin(theta);
        return Vec2{c * x - s * y, s * x + c * y};
    }

    Vec2 Vec2::operator+(const Vec2 &other) const noexcept {
        return Vec2{x + other.x, y + other.y};
    }

    Vec2 Vec2::operator-(const Vec2 &other) const noexcept {
        return Vec2{x - other.x, y - other.y};
    }

    Vec2 Vec2::operator*(double scalar) const noexcept {
        return Vec2{x * scalar, y * scalar};
    }

    Vec2 Vec2::operator/(double scalar) const {
        // Guard the zero divisor for the same reason normalized() does: dividing
        // a double by 0.0 doesn't throw on its own — it yields inf/nan, which
        // then silently poisons any expression this result feeds into. Throwing
        // stops the bad value at the source instead of letting it propagate.
        if (scalar == 0.0) {
            throw std::invalid_argument("Vec2: division by zero scalar");
        }
        return Vec2{x / scalar, y / scalar};
    }

    Vec2 Vec2::operator-() const noexcept {
        return Vec2{-x, -y};
    }

    // The free-function overload (declared at namespace scope in the header) so
    // that `2.0 * v` works as well as `v * 2.0`.
    Vec2 operator*(double scalar, const Vec2 &v) noexcept {
        return v * scalar;  // delegate to the member operator*; write the math once
    }
} // namespace tracker::geometry
