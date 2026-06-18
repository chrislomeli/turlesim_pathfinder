// A closed 1-D range [low, high] — what the Python `(low, high)` tuples for
// `arena` and `bounds` become once they have a name and a type. A plain value,
// like Vec2: just two numbers with meaning, so it's an aggregate `struct` you
// build with `Interval{lo, hi}`.
//
// Deliberately DUMB: it does not enforce low < high. Ordering is a trust-boundary
// concern, so the *Config* validates it (throwing) before an Interval is trusted.
// Core values stay cheap and assumption-free; validation lives one layer up.

#pragma once

namespace tracker::geometry {

struct Interval {
    double low;
    double high;

    // Width of the range. constexpr ⇒ the body lives here in the header and can
    // be evaluated at compile time (e.g. for a constexpr DEFAULT_BOUNDS).
    [[nodiscard]] constexpr double length() const noexcept { return high - low; }

    // Is `value` inside [low, high]? Used by Config to check spawn bounds lie
    // within the arena, and by the world when sampling spawn points.
    [[nodiscard]] constexpr bool contains(double value) const noexcept {
        return low <= value && value <= high;
    }
};

}  // namespace tracker::geometry
