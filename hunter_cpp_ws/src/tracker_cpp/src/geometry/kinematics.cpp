// Definition for geometry/kinematics.hpp.

#include "geometry/kinematics.hpp"
#include "geometry/angles.hpp"  // wrap_to_pi (same tracker::geometry namespace)

namespace tracker::geometry {

Pose2D simulate_step(const Pose2D& pose,
                     const control::Command& command,
                     double dt) noexcept {
    // Move along the CURRENT heading: a unicycle can only drive in the direction
    // it faces, so the displacement is (unit heading) * (forward speed * time).
    const Vec2 facing = pose.heading();
    const Vec2 new_position = pose.pos + facing * (command.linear * dt);

    // Rotate in place by the yaw rate over dt, wrapped back into (-pi, pi].
    const double new_theta = wrap_to_pi(pose.theta + command.angular * dt);

    // C++ has no bare tuple return — construct the Pose2D we promised to return.
    return Pose2D{new_position, new_theta};
}

}  // namespace tracker::geometry
