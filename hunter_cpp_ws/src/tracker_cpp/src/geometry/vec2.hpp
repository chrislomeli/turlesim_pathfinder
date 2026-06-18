// A small, immutable 2D vector — the workhorse value of the tracking core.
//
// This is the C++ twin of the Python `Vec2` frozen dataclass. "Immutable" here
// is by *convention*: the data members are public, but every method is `const`
// and every operation returns a brand-new Vec2 instead of mutating `this`.
// (Python's `frozen=True` forbids attribute assignment at runtime; C++ has no
// exact equivalent for a copyable value type, so we lean on const methods +
// value semantics, which is the idiomatic way to express "this is a value".)

#pragma once  // header include-guard: ensures this file is pasted in only once
              // per translation unit, even if #included via several paths.

namespace tracker::geometry {  // namespaces are C++'s packages; this mirrors
                               // the tracker_pkg.geometry path.

class Vec2 {
public:
    // Public data members, named plainly `x`/`y` (no trailing underscore — that
    // suffix conventionally marks *private* members, so it would mislead here).
    // This is how mainstream C++ math libraries expose a small value type.
    double x;
    double y;

    // --- construction ------------------------------------------------------
    // `constexpr` lets the compiler build a Vec2 at compile time when the args
    // are known then; defined inline here because constexpr needs the body
    // visible. The rest of the methods live in vec2.cpp to show the standard
    // header(declaration)/source(definition) split.
    constexpr Vec2(double x, double y) : x(x), y(y) {}

    // Named constructor (the Python @classmethod from_angle). A static member
    // function returns a Vec2; call it as Vec2::from_angle(theta).
    static Vec2 from_angle(double theta, double length = 1.0) noexcept;

    // --- magnitude / direction --------------------------------------------
    // [[nodiscard]] makes the compiler warn if you call these and ignore the
    // result — they have no side effects, so ignoring them is always a bug.
    // `noexcept` documents (and lets the compiler assume) these cannot throw.
    [[nodiscard]] double magnitude() const noexcept;
    [[nodiscard]] double magnitude_sq() const noexcept;  // skip the sqrt when only comparing
    [[nodiscard]] double direction() const noexcept;      // heading in (-pi, pi]
    [[nodiscard]] Vec2 normalized() const;                // CAN throw on zero-length (no noexcept)

    // --- products ----------------------------------------------------------
    // `const Vec2&` = pass by const reference: no copy, can't modify the arg.
    [[nodiscard]] double dot(const Vec2& other) const noexcept;
    [[nodiscard]] double cross(const Vec2& other) const noexcept;     // 2D scalar cross
    [[nodiscard]] double angle_to(const Vec2& other) const noexcept;  // signed, (-pi, pi]
    [[nodiscard]] Vec2 rotated(double theta) const noexcept;          // ccw by theta

    // --- operators ---------------------------------------------------------
    // Operator overloads: these let you write a + b, a - b, v * 2.0, -v, a == b.
    // All are noexcept EXCEPT operator/, which guards a zero divisor by throwing.
    [[nodiscard]] Vec2 operator+(const Vec2& other) const noexcept;
    [[nodiscard]] Vec2 operator-(const Vec2& other) const noexcept;
    [[nodiscard]] Vec2 operator*(double scalar) const noexcept;
    [[nodiscard]] Vec2 operator/(double scalar) const;  // throws on zero divisor (no noexcept)
    [[nodiscard]] Vec2 operator-() const noexcept;  // unary minus (negation)

    // `= default` asks the compiler to write member-wise == for us (compares x
    // and y). Note: this is *exact* double equality — fine for "is this the
    // same value", but in tests we compare with a tolerance instead.
    [[nodiscard]] bool operator==(const Vec2& other) const noexcept = default;
};

// Free function so `2.0 * v` works too (the Python __rmul__). It can't be a
// member because the left operand is a double, not a Vec2.
[[nodiscard]] Vec2 operator*(double scalar, const Vec2& v) noexcept;

}  // namespace tracker::geometry
