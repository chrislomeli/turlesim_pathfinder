// Validated configuration — the trust boundary for tuning values.
// (Spec: python_core/config.py, minus YAML loading.)
//
// Gains, caps, radii and bounds are external-ish values worth validating: no
// negative gains, no zero timestep, bounds that are actually ordered and sit
// inside the arena. This layer turns "some numbers from outside" (ROS params,
// hand-written code) into values the pure core can trust.
//
// LAYERING — the arrow points one way: config depends DOWN on the core
// (ControlParams, Pose2D) and on World; nothing in core/ or world ever includes
// this. That's why this lives in its own tracker::config namespace and src/config/
// directory rather than mixed into geometry. Parse/validate once at startup,
// then hand plain values down.
//
// VALIDATION STYLE — Python used a frozen dataclass + __post_init__, so an
// invalid Config could never exist. C++ has no __post_init__, and we want to keep
// these as plain aggregates (default member initializers + designated init, like
// ControlParams). So the chosen idiom is: aggregate data + an explicit
// `validate()` that THROWS std::invalid_argument at the guard point. Call it once
// where config enters the program (e.g. at the top of build_world()). The
// alternative — a class with a validating constructor and private getters —
// enforces the invariant harder but loses designated initializers; not worth it
// here.

#pragma once

#include <string>

#include "geometry/interval.hpp"
#include "hunt/world.hpp"             // WorldParams, World
#include "control/control_params.hpp"     // the plain core value we hand down

namespace tracker::app {
    // Tunable gains and limits for the control law. Mirrors the core ControlParams,
    // but as a *validating* twin: same fields, plus validate() and a conversion that
    // hands the trusted values down to the core as a plain value.
    struct ControlConfig {
        double k_linear = 1.0; // forward-speed gain        (>= 0)
        double k_angular = 4.0; // turn-rate gain            (>= 0)
        double max_linear = 2.0; // forward-speed cap, units/s (> 0)
        double max_angular = 6.0; // yaw-rate cap, rad/s        (> 0)
        double slowdown_radius = 1.5; // ease-in distance to target (> 0)

        // Throw std::invalid_argument if any knob is out of range. Your body.
        void validate() const;

        // Hand the validated values down to the pure core as a plain value. The
        // Python to_params(); here it's just a field-for-field copy into the core
        // struct (no validation — that already happened).
        [[nodiscard]] control::ControlParams to_params() const;
    };

    // Top-level configuration for a hunt.
    struct Config {
        ControlConfig control = {};
        std::string hunter = "turtle1"; // name of the hunting turtle
        double collision_radius = 0.5; // catch distance, units       (> 0)
        geometry::Interval arena{0.0, 11.088}; // full arena extent      (low < high)
        geometry::Interval bounds{0.5, 10.5}; // spawn range            (low < high)
        double min_separation = 0.0; // min spacing between turtles (>= 0)
        double dt = 0.05; // control/sim timestep, s     (> 0)

        // Validate this whole config (delegates to control.validate(), checks the
        // scalars, that both intervals are ordered, and that bounds lie within
        // arena). Throws std::invalid_argument on the first failure. Your body.
        void validate() const;

        // The assembly point: validate, then build a World from these values. This
        // is where validated config becomes a world. `hunter_state` is optional, as
        // in World's constructor.
        [[nodiscard]] hunt::World build_world(
            std::optional<geometry::Pose2D> hunter_state = std::nullopt) const;
    };
} // namespace tracker::app
