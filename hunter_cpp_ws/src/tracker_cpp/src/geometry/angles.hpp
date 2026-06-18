// Angle utilities — small, pure, stateless free functions over radians.
//
// `wrap_to_pi` lives here, not in the controller, because it's pure angle math
// with no control state. This is the natural home for a FREE FUNCTION: a helper
// that belongs to no class, so you don't invent a class just to house it (the
// big difference from Java/Python). Both the controller and the kinematics step
// depend on it, which is the other reason it belongs in the shared geometry core
// rather than buried inside one component.

#pragma once

namespace tracker::geometry {

// Wrap an angle into (-pi, pi].
[[nodiscard]] double wrap_to_pi(double angle) noexcept;

}  // namespace tracker::geometry
