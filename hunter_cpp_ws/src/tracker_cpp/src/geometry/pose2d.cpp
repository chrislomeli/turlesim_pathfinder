// Definition for Pose2D::heading (the only non-trivial member).
//
// >>> YOUR TASK <<<
// The body below is a STUB: it compiles but returns a placeholder, so the
// pose2d test fails. Replace it with the real one-liner. Spec: python_core/pose.py.

#include "geometry/pose2d.hpp"

namespace tracker::geometry {

Vec2 Pose2D::heading() const noexcept {
    return Vec2::from_angle(theta);  // placeholder
}

}  // namespace tracker::geometry
