// The tunable knobs of the control law, bundled into one value.
//
// C++ twin of the Python `ControlParams` dataclass. Two deliberate differences:
//
//   1. The defaults live right here as "default member initializers". Construct
//      `ControlParams{}` to get all defaults, or override some with C++20
//      designated initializers: `ControlParams{.max_linear = 3.0}`.
//
//   2. The Python `to_kwargs()` method is GONE. Its only job was to splat this
//      struct into Python keyword arguments. C++ has no **kwargs — you pass the
//      whole struct by `const&` instead — so the bridge simply isn't needed.

#pragma once

namespace tracker::control {

struct ControlParams {
    double k_linear = 1.0;         // forward-speed gain (proportional to distance)
    double k_angular = 4.0;        // turn-rate gain (proportional to heading error)
    double max_linear = 2.0;       // hard cap on forward speed, units/s
    double max_angular = 6.0;      // hard cap on yaw rate, rad/s
    double slowdown_radius = 1.5;  // inside this distance, ease forward speed toward 0
};

}  // namespace tracker::control
