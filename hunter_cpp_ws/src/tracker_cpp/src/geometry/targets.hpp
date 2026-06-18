// Target selection and collision detection — pure geometry over positions.
// Answers two questions: "which target is closest?" and "have we hit it yet?"
//
// Both are stateless transforms, so they're FREE FUNCTIONS, not a class. Two
// modern-C++ idioms show up here:
//   * std::optional<size_t> for "an index, or nothing" (nearest of an empty set)
//   * std::span<const Vec2>  for "a read-only view over any contiguous range",
//     so callers can pass a std::vector, array, etc. without us owning a copy.

#pragma once

#include <cstddef>   // std::size_t
#include <optional>  // std::optional
#include <span>      // std::span (C++20)

#include "geometry/vec2.hpp"

namespace tracker::geometry {

// Index of the target closest to `position`, or std::nullopt if `targets` is
// empty. (Compare squared distance — we only need the ordering, not the sqrt.)
[[nodiscard]] std::optional<std::size_t> nearest_target(const Vec2& position,
                                                        std::span<const Vec2> targets) noexcept;

// True once `position` is within `radius` of `target`.
[[nodiscard]] bool has_collided(const Vec2& position, const Vec2& target, double radius) noexcept;

}  // namespace tracker::geometry
