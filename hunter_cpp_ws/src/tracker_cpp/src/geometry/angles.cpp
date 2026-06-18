// Definition for geometry/angles.hpp.

#include "geometry/angles.hpp"

#include <cmath>  // std::sin, std::cos, std::atan2

namespace tracker::geometry {

// Fold any angle into (-pi, pi] by round-tripping through sin/cos and back via
// atan2. Keeps a heading error from jumping as it crosses the +/-pi seam.
double wrap_to_pi(double angle) noexcept {
    return std::atan2(std::sin(angle), std::cos(angle));
}

}  // namespace tracker::geometry
