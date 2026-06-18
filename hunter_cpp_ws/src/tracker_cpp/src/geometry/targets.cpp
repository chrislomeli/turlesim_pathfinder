// Definitions for geometry/targets.hpp. (Spec: python_core/targets.py.)

#include "geometry/targets.hpp"

#include <limits>  // std::numeric_limits

namespace tracker::geometry {

    std::optional<std::size_t> nearest_target(const Vec2 &position,
                                              const std::span<const Vec2> targets) noexcept {
        // The optional itself carries "no result": it starts empty (nullopt) and
        // stays that way if the loop never runs, so an empty list returns nullopt
        // with no sentinel value to smuggle around.
        std::optional<std::size_t> best_index;
        double best_d2 = std::numeric_limits<double>::infinity();
        for (std::size_t i = 0; i < targets.size(); ++i) {  // size_t matches .size()
            if (const double d2 = (targets[i] - position).magnitude_sq(); d2 < best_d2) {
                best_d2 = d2;
                best_index = i;
            }
        }
        return best_index;
    }

    bool has_collided(const Vec2 &position, const Vec2 &target, const double radius) noexcept {
        const Vec2 t = target - position;
        return t.magnitude_sq() <= radius * radius;
    }

} // namespace tracker::geometry
