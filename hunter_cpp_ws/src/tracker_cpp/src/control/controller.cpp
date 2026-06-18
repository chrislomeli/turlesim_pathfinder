// Definitions for control/controller.hpp — the control law.

#include "control/controller.hpp"
#include "geometry/vec2.hpp"
#include "geometry/angles.hpp"  // geometry::wrap_to_pi

#include <algorithm>  // std::clamp (the C++17 replacement for Python's _clamp), std::max
#include <cmath>      // std::cos

namespace tracker::control {
    Command Controller::compute_velocity(const geometry::Vec2 &position,
                                         const double theta,
                                         const geometry::Vec2 &target) const noexcept {
        // Vector from us to the target, and how far away it is.
        const geometry::Vec2 to_target = target - position;
        const double distance = to_target.magnitude();

        // Signed heading error: the angle from where we face to where the target is.
        const geometry::Vec2 facing = geometry::Vec2::from_angle(theta);
        const double angle_to_target = facing.angle_to(to_target);
        const double heading_error = geometry::wrap_to_pi(angle_to_target);

        // Turn proportionally to the heading error, capped at +/-max_angular.
        const double angular =
            std::clamp(params_.k_angular * heading_error, -params_.max_angular, params_.max_angular);

        // The anti-overshoot finesse: scale forward speed by how well we're aimed.
        // Facing the target -> 1; 90 deg off -> 0 (pure rotation); facing away ->
        // 0 (we never reverse).
        const double alignment = std::max(0.0, std::cos(heading_error));

        // Forward speed grows with distance, eases toward 0 inside the slowdown
        // radius so we arrive rather than overshoot, and is capped at max_linear.
        double speed = params_.k_linear * distance;
        if (distance < params_.slowdown_radius) {
            speed *= distance / params_.slowdown_radius;
        }
        const double linear = std::clamp(speed, 0.0, params_.max_linear) * alignment;

        return Command{linear, angular};
    }
} // namespace tracker::control
