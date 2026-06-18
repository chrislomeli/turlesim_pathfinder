//
// Created by Chris Lomeli on 6/17/26.
//

#include "Hunter.hpp"

#include <algorithm>

namespace tracker::app {

    Hunter::Hunter(hunt::TurtleIO &io, const Config &config) :  world_(config.build_world()),  io_(io), config_(config) {
        io.subscribe_pose(world_.hunter_name(), [&](const geometry::Pose2D &pose) { on_pose(pose); });
    }

    std::vector<std::string> Hunter::spawn_targets(int n, std::mt19937 &rng) {
        std::vector<std::string> names = world_.populate(n, rng);
        for (const auto &name : names) {
            auto h = world_.pose_of(name);
            auto c = io_.spawn(h.x(), h.y(), h.theta, name);
        }
        return names;

    }

    void Hunter::on_pose(const geometry::Pose2D &pose) {
        if (done_) return;  // nothing left to chase; ignore late poses

        world_.set_hunter_pose(pose);
        const auto result = world_.plan();

        // A catch removes the target from both the world map and turtlesim.
        if (result.hit.has_value()) {
            caught_.push_back(*result.hit);
            world_.remove_turtle(*result.hit);
            io_.kill(*result.hit);
        }

        // Per-tick output: publish the chase velocity. plan() already hands back a
        // zero command once done, so this also stops the hunter. On the real robot
        // this is what replaces step()'s offline simulate_step.
        io_.command(world_.hunter_name(), result.command);
        done_ = result.done;
    }
}
