// The control law: given where we are and where the target is, decide how fast
// to drive forward and how fast to turn.
//
// `Controller` is a CLASS because it has state worth owning: the ControlParams.
// The node configures one Controller once, then calls compute_velocity() many
// times. Bundling "config + the operation that uses it" is exactly when a class
// earns its keep. (The pure angle helper it leans on, wrap_to_pi, has no state,
// so it's a free function and lives in geometry/angles.hpp.)

#pragma once

#include "geometry/vec2.hpp"
#include "control/command.hpp"
#include "control/control_params.hpp"

namespace tracker::control {

class Controller {
public:
    // Construct with a set of params (defaults to ControlParams{} = all defaults).
    // `explicit` blocks an accidental implicit ControlParams -> Controller convert.
    explicit Controller(const ControlParams &params = {}) : params_(params) {}

    [[nodiscard]] Command compute_velocity(const geometry::Vec2& position,
                                           double theta,
                                           const geometry::Vec2& target) const noexcept;

private:
    ControlParams params_;
};

}  // namespace tracker::control
