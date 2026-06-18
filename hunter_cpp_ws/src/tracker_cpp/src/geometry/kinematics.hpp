// The unicycle MOTION MODEL — renamed from the Python's overloaded "sim".
//
// `simulate_step` integrates one timestep forward: given a pose and a body-frame
// command, where does the turtle end up? It's pure kinematics (no state, no I/O,
// no ROS) — the same equation the offline simulator and the closed-loop test
// both plug in. This is the *model* of how the plant moves, which is why it sits
// in the core next to Vec2/Pose2D, NOT in the application-level sim/ backend that
// merely *calls* it.
//
// Naming note: the Python called this file `sim.py`, which collided with the
// whole `sim/` package (the stateful turtlesim stand-in). `kinematics` says what
// it actually is — a motion model, not a simulator.

#pragma once

#include "geometry/pose2d.hpp"
#include "control/command.hpp"

namespace tracker::geometry {
    // Advance a unicycle by `dt` seconds under `command` (forward-Euler: move along
    // the CURRENT heading, then update the heading). Returns the new pose.
    //
    // `control::Command` resolves via the enclosing `tracker` namespace. This is the
    // one core function that bridges a geometry value (Pose2D) and a control value
    // (Command).
    [[nodiscard]] Pose2D simulate_step(const Pose2D &pose,
                                       const control::Command &command,
                                       double dt) noexcept;
} // namespace tracker::geometry
