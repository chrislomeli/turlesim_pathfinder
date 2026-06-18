// A 2D pose: position plus heading — "where something is and which way it faces"
// (x, y, theta). The in-domain twin of a ROS Pose message, minus the velocity
// fields the controller never needs. Stays free of any ROS/message types; the
// TurtleIO boundary converts between this and the wire format.

#pragma once

#include "geometry/vec2.hpp"

namespace tracker::geometry {

    struct Pose2D {
        Vec2 pos{0.0, 0.0};
        double theta = 0.0; // heading in radians; default-member-initialized to 0

        // Thin accessors mirroring the Python @property hops, so callers can say
        // pose.x() instead of pose.pos.x. Trivial enough to define inline + constexpr.
        [[nodiscard]] constexpr double x() const noexcept { return pos.x; }
        [[nodiscard]] constexpr double y() const noexcept { return pos.y; }

        // Unit vector pointing along `theta`. Declared here, defined in the .cpp —
        // your one body to fill in.
        [[nodiscard]] Vec2 heading() const noexcept;
    };
} // namespace tracker::geometry
