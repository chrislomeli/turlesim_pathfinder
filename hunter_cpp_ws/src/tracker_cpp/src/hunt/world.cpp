// Definitions for hunt/world.hpp. (Spec: python_core/world.py.)
//
// The World composes the pure-geometry core (nearest_target / has_collided /
// simulate_step) and the control law (Controller) over a name -> Pose2D map.
// `plan()` is the read-only decision the real ROS node reuses verbatim; `step()`
// is the offline wrapper that also advances the hunter with simulate_step (the
// part turtlesim does on the real robot — see step() for the full note).

#include "hunt/world.hpp"

#include <algorithm>  // std::ranges::all_of (min-separation check)
#include <format>     // std::format (auto-naming "targetN")
#include <numbers>    // std::numbers::pi (random spawn heading)
#include <ranges>     // std::views::filter / transform / keys
#include <stdexcept>  // std::runtime_error
#include <utility>    // std::move

#include "control/controller.hpp"   // Controller::compute_velocity
#include "geometry/kinematics.hpp"  // simulate_step
#include "geometry/targets.hpp"     // nearest_target, has_collided

namespace tracker::hunt {
    // params_ is constructed first (it's declared first), so controller_(params_.control)
    // safely reads the already-moved-in control knobs. Building the Controller once here
    // means plan() can reuse it every tick instead of reconstructing it.
    World::World(WorldParams params,
                 const std::optional<geometry::Pose2D> &hunter_state)
        : params_(std::move(params)),
          controller_(params_.control) {
        // The hunter is just the first named entry; everyone added later is a target.
        turtles_[params_.hunter] =
                hunter_state.value_or(geometry::Pose2D{DEFAULT_SPAWN, 0.0});
    }

    std::vector<std::string> World::targets() const {
        auto filtered = turtles_
                        | std::views::filter([this](const auto &pair) { return pair.first != params_.hunter; })
                        | std::views::keys;

        return {filtered.begin(), filtered.end()};
    }

    bool World::is_clear(const geometry::Vec2 &position) const {
        if (params_.min_separation <= 0.0) {
            return true;
        }
        const double min_sep_sq = params_.min_separation * params_.min_separation;
        return std::ranges::all_of(
            turtles_ | std::views::values,
            [&](const geometry::Pose2D &state) {
                return (state.pos - position).magnitude_sq() >= min_sep_sq;
            });
    }

    std::string World::spawn(const geometry::Vec2 &position,
                             const std::optional<std::string> &name,
                             const double theta) {
        // Auto-name "targetN" only when no name was given. NOT optional::value_or here:
        // value_or always evaluates its argument, so it would bump spawn_counter_ even
        // for explicitly-named spawns. The ternary formats (and increments) only when
        // `name` is empty, matching the Python `if name is None` branch.
        const std::string resolved =
                name ? *name : std::format("target{}", ++spawn_counter_);
        turtles_[resolved] = geometry::Pose2D{position, theta};
        return resolved;
    }

    std::string World::spawn_random(std::mt19937 &rng,
                                    const std::optional<std::string> &name,
                                    int max_attempts) {
        std::uniform_real_distribution<double> coord{params_.bounds.low, params_.bounds.high};
        std::uniform_real_distribution<double> angle{-std::numbers::pi, std::numbers::pi};

        const auto candidates = std::views::iota(0, max_attempts)
                                | std::views::transform([&](int) {
                                    return geometry::Vec2{coord(rng), coord(rng)};
                                });

        for (const geometry::Vec2 &position: candidates) {
            if (is_clear(position)) {
                return spawn(position, name, angle(rng));
            }
        }

        throw std::runtime_error("no spawn location found");
    }

    std::vector<std::string> World::populate(int n, std::mt19937 &rng) {
        std::vector<std::string> names;
        names.reserve(n);
        for (int i = 0; i < n; ++i) names.push_back(spawn_random(rng));
        return names;
    }

    geometry::Pose2D World::hunter_state() const {
        return turtles_.at(params_.hunter);
    }

    const std::string& World::hunter_name() const noexcept {
        return params_.hunter;
    }

    geometry::Pose2D World::pose_of(const std::string& name) const {
        return turtles_.at(name);  // throws std::out_of_range if absent
    }

    void World::set_hunter_pose(const geometry::Pose2D& pose) {
        turtles_[params_.hunter] = pose;
    }

    void World::remove_turtle(const std::string& name) {
        turtles_.erase(name);  // erase-by-key is a no-op when the key is absent
    }

    std::optional<std::string> World::nearest() const {
        const auto names = targets();
        if (names.empty()) {
            return std::nullopt;
        }
        const auto position = hunter_state().pos;
        const auto target_names = std::views::transform(names, [&](const auto &name) { return turtles_.at(name).pos; });
        const auto other = std::vector<geometry::Vec2>(target_names.begin(), target_names.end());
        if (const auto idx = geometry::nearest_target(position, other); idx.has_value()) {
            return names.at(*idx);
        }
        return std::nullopt;
    }


    StepResult World::plan() const {
        // No targets left -> nothing to chase; idle command and done.
        const auto names = targets();
        if (names.empty()) {
            return StepResult(control::Command(0.0, 0.0), std::nullopt, std::nullopt, true);
        }

        // Chase the nearest target: command a velocity from the hunter toward it.
        const auto [pos, theta] = turtles_.at(params_.hunter);
        const std::string target_name = nearest().value();  // non-empty names ⇒ has_value
        const auto goal = turtles_.at(target_name).pos;
        const auto command = controller_.compute_velocity(pos, theta, goal);

        // Within catch range ⇒ report a "hit". `done` is true only when this was the
        // last target, so catching it empties the field. plan() reports but never
        // removes anything — acting on the hit is step()'s (or the ROS node's) job.
        if (geometry::has_collided(pos, goal, params_.collision_radius)) {
            return StepResult(command, target_name, target_name, names.size() == 1);
        }

        return StepResult(command, target_name, std::nullopt, false);
    }


    StepResult World::step(double dt) {
        const StepResult result = plan();

        // Remove a caught target (offline equivalent of the ROS `/kill` the hit triggers).
        if (result.hit.has_value()) {
            turtles_.erase(*result.hit);
        }

        // Advance the hunter — but skip it on the final catch (done), since there's no
        // one left to chase and the field is empty.
        //
        // This simulate_step call is THE line that disappears on the real robot. Offline
        // there is no turtlesim, so we integrate the motion model ourselves to get the
        // next pose. On ROS2 you instead publish `result.command` as a Twist; turtlesim's
        // own integrator moves the turtle and the new pose returns via the /pose
        // subscription. Same unicycle model either way — which is exactly why plan()
        // (the decision) is reused verbatim and only this integration step is swapped.
        if (result.target.has_value() && !result.done) {
            const geometry::Pose2D state = turtles_.at(params_.hunter);
            turtles_.at(params_.hunter) = geometry::simulate_step(state, result.command, dt);
        }
        return result;
    }


    int World::run(const double dt, int max_steps) {
        // Tick until the field is empty; return the 1-based number of steps taken.
        for (int step_count = 0; step_count < max_steps; ++step_count) {
            if (step(dt).done) {
                return step_count + 1;
            }
        }
        throw std::runtime_error("hunt did not finish within max_steps");
    }
} // namespace tracker::hunt
