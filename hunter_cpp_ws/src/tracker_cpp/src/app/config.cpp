// Definitions for app/config.hpp. (Spec: python_core/config.py, no YAML.)
//
// The validation idiom (see the header): plain aggregates + explicit validate()
// that THROWS std::invalid_argument at the guard point. Python enforced this in
// a frozen dataclass __post_init__, so an invalid Config could never exist; C++
// has no __post_init__, so we validate once where config enters the program —
// here, at the top of build_world().

#include "app/config.hpp"

#include <format>      // std::format — readable "got X" messages, like Python's f-strings
#include <stdexcept>   // std::invalid_argument — the guard-point exception
#include <utility>     // std::move

namespace tracker::app {

namespace {
// Mirror of Python's `_require`: throw with a message unless the condition holds.
// Local to this file (anonymous namespace), so it isn't part of the public API.
void require(bool condition, const std::string& message) {
    if (!condition) {
        throw std::invalid_argument(message);
    }
}
}  // namespace

void ControlConfig::validate() const {
    require(k_linear >= 0, std::format("k_linear must be >= 0, got {}", k_linear));
    require(k_angular >= 0, std::format("k_angular must be >= 0, got {}", k_angular));
    require(max_linear > 0, std::format("max_linear must be > 0, got {}", max_linear));
    require(max_angular > 0, std::format("max_angular must be > 0, got {}", max_angular));
    require(slowdown_radius > 0,
            std::format("slowdown_radius must be > 0, got {}", slowdown_radius));
}

control::ControlParams ControlConfig::to_params() const {
    // Field-for-field copy into the core value. No validation here — that already
    // happened in validate(); this just hands the trusted numbers down.
    return control::ControlParams{
        .k_linear = k_linear,
        .k_angular = k_angular,
        .max_linear = max_linear,
        .max_angular = max_angular,
        .slowdown_radius = slowdown_radius,
    };
}

void Config::validate() const {
    control.validate();
    require(collision_radius > 0,
            std::format("collision_radius must be > 0, got {}", collision_radius));
    require(min_separation >= 0,
            std::format("min_separation must be >= 0, got {}", min_separation));
    require(dt > 0, std::format("dt must be > 0, got {}", dt));

    // Both intervals must be properly ordered (Interval itself stays dumb and
    // does not enforce this — ordering is a trust-boundary concern, so it lives
    // here). Then spawn bounds must sit inside the arena.
    require(arena.low < arena.high,
            std::format("arena must be (low, high) with low < high, got ({}, {})",
                        arena.low, arena.high));
    require(bounds.low < bounds.high,
            std::format("bounds must be (low, high) with low < high, got ({}, {})",
                        bounds.low, bounds.high));
    require(bounds.low >= arena.low && bounds.high <= arena.high,
            std::format("spawn bounds ({}, {}) must lie within arena ({}, {})",
                        bounds.low, bounds.high, arena.low, arena.high));
}

hunt::World Config::build_world(std::optional<geometry::Pose2D> hunter_state) const {
    // The assembly point: validate first, then translate the validated config
    // into a WorldParams and construct the World. Note World takes only what it
    // needs (no `arena`, no `dt` — those belong to the app/sim layer, not the map).
    validate();
    hunt::WorldParams params{
        .hunter = hunter,
        .bounds = bounds,
        .collision_radius = collision_radius,
        .control = control.to_params(),
        .min_separation = min_separation,
    };
    return hunt::World{std::move(params), hunter_state};
}

}  // namespace tracker::app
