// The world map: every turtle keyed by name, plus the hunt logic over it.
// (Spec: python_core/world.py.)
//
// State is `name -> Pose2D` — exactly what the ROS node holds, where each
// /turtleN/pose subscription updates one entry. The hunter is just another named
// turtle in that map; "targets" are everyone else. This layer is PURE (no ROS,
// no TurtleIO): it composes the core math over Pose2D values so the whole hunt
// can be simulated and tested offline.
//
// Two C++ shape-decisions vs the Python:
//
//   * Construction. Python used keyword-only args; C++ has no kwargs, so the
//     knobs are bundled into a `WorldParams` aggregate passed by const&, the
//     same pattern as Controller taking ControlParams. Config (one layer up)
//     fills a WorldParams and hands it down — note World does NOT include config.
//
//   * The map type. Python `dict` preserves INSERTION order, which subtly drives
//     nearest()'s tie-break and auto-naming. std::unordered_map does not; we use
//     std::map for DETERMINISTIC iteration. It iterates in KEY (alphabetical)
//     order, so it diverges from Python once you pass target9 -> target10 — fine
//     for our purposes, but know it's a deliberate, not accidental, difference.

#pragma once

#include <cstddef>   // std::size_t
#include <map>       // std::map
#include <optional>  // std::optional
#include <random>    // std::mt19937
#include <string>    // std::string
#include <vector>    // std::vector

#include "geometry/interval.hpp"
#include "geometry/pose2d.hpp"
#include "geometry/vec2.hpp"
#include "control/command.hpp"
#include "control/controller.hpp"
#include "control/control_params.hpp"

namespace tracker::hunt {

// turtlesim's arena runs ~0..11.08 on both axes; keep a margin off the walls.
inline constexpr geometry::Interval DEFAULT_BOUNDS{0.5, 10.5};
inline constexpr geometry::Vec2 DEFAULT_SPAWN{5.544, 5.544};  // turtlesim center, turtle1's start

// The construction-time knobs of a World — the C++ stand-in for Python's
// keyword-only constructor args. Plain aggregate with default member initializers,
// so `WorldParams{}` is all-defaults and `WorldParams{.collision_radius = 0.7}`
// overrides one field. `hunter_state` is the one optional, so it's a separate
// constructor argument rather than a member here.
struct WorldParams {
    std::string hunter = "turtle1";                  // name of the hunting turtle
    geometry::Interval bounds = DEFAULT_BOUNDS;       // spawn range
    double collision_radius = 0.5;                    // catch distance (units)
    control::ControlParams control = {};             // control-law knobs
    double min_separation = 0.0;                      // min spacing at spawn (0 = off)
};

// What happened in one tick of the hunt. A pure value (struct). The Python
// `str | None` fields become std::optional<std::string>: present = a name,
// nullopt = "none". `command` is always present (zeros when idle).
struct StepResult {
    control::Command command;            // what we told the hunter to do
    std::optional<std::string> target;   // name being chased, or nullopt if none left
    std::optional<std::string> hit;      // name removed this tick by a collision, else nullopt
    bool done;                           // true once no targets remain
};

class World {
public:
    // hunter_state defaults to nullopt -> the hunter spawns at DEFAULT_SPAWN.
    explicit World(WorldParams  params,
                   const std::optional<geometry::Pose2D> &hunter_state = std::nullopt);

    // --- population --------------------------------------------------------
    // Names of all turtles that aren't the hunter. (Python `targets` @property;
    // a method here because it builds a fresh vector each call.)
    [[nodiscard]] std::vector<std::string> targets() const;

    // Add a target at `position`. Auto-names "targetN" when `name` is nullopt;
    // returns the actual name used.
    std::string spawn(const geometry::Vec2& position,
                      const std::optional<std::string>& name = std::nullopt,
                      double theta = 0.0);

    // Spawn a target at a uniformly random point inside `bounds`. With
    // min_separation > 0, rejection-samples so the new turtle clears every
    // existing one (hunter included). Throws std::runtime_error if it can't find
    // a clear spot in `max_attempts` tries (bounds too crowded).
    std::string spawn_random(std::mt19937& rng,
                             const std::optional<std::string>& name = std::nullopt,
                             int max_attempts = 100);

    // Spawn `n` random targets; return their names.
    std::vector<std::string> populate(int n, std::mt19937& rng);

    // --- queries -----------------------------------------------------------
    [[nodiscard]] geometry::Pose2D hunter_state() const;

    // The hunter's name — what Hunter passes to io.subscribe_pose(...). Python
    // read this off `world.hunter` directly; here `params_` is private, so it's
    // an accessor. Returns a const ref (no copy); valid for the World's lifetime.
    [[nodiscard]] const std::string& hunter_name() const noexcept;

    // Latest pose of a named turtle. Hunter uses this in spawn_targets() to read
    // a freshly-populated target's pose before asking the backend to spawn it.
    // Throws std::out_of_range if `name` isn't present (std::map::at).
    [[nodiscard]] geometry::Pose2D pose_of(const std::string& name) const;

    // Name of the target closest to the hunter, or nullopt if none remain.
    [[nodiscard]] std::optional<std::string> nearest() const;

    // --- external updates (the ROS boundary) -------------------------------
    // The two mutations Python did by poking `world.turtles` directly from
    // Hunter.on_pose; the map is private here, so World exposes them by name.
    // On the real robot the hunter's pose arrives via the /pose subscription
    // (set_hunter_pose) and a catch triggers a /kill (remove_turtle) — neither
    // is the offline step()'s job, which is why plan() stays read-only.

    // Overwrite the hunter's pose with the one just delivered by the subscription.
    void set_hunter_pose(const geometry::Pose2D& pose);

    // Remove a turtle from the map (the caught target). No-op if already gone.
    void remove_turtle(const std::string& name);

    // --- the hunt ----------------------------------------------------------
    // Decide what to do this instant — READ-ONLY (const). Picks the nearest
    // target, computes the velocity command toward it, and reports whether the
    // hunter is already within collision range. Does NOT move or remove anything.
    // This is the piece the real ROS node reuses verbatim.
    [[nodiscard]] StepResult plan() const;

    // Advance one OFFLINE tick: plan, remove any caught target, then integrate
    // the hunter's motion with simulate_step (the line that disappears on the
    // real robot, where turtlesim does the moving). Mutating ⇒ non-const.
    StepResult step(double dt);

    // Drive the whole hunt to completion offline; return the number of steps.
    // Throws std::runtime_error if it doesn't finish within max_steps.
    int run(double dt, int max_steps = 100000);

private:
    // True if `position` respects min_separation from every existing turtle.
    [[nodiscard]] bool is_clear(const geometry::Vec2& position) const;

    WorldParams params_;
    control::Controller controller_;
    std::map<std::string, geometry::Pose2D> turtles_;  // the single source of truth
    int spawn_counter_ = 0;                            // backs the "targetN" auto-naming
};

}  // namespace tracker::hunt
