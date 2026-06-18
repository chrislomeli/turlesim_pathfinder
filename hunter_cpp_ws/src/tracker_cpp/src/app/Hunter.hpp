//
// Created by Chris Lomeli on 6/17/26.
//
#pragma once


#include "config.hpp"
#include "hunt/ports.hpp"

namespace tracker::app {

    class Hunter {

    public:
       Hunter(hunt::TurtleIO &io, const Config &config);


       std::vector<std::string> spawn_targets(int n, std::mt19937 &rng);

        void on_pose(const geometry::Pose2D &pose);

    private:
        hunt::World world_;
        hunt::TurtleIO &io_;
        Config config_;
        std::vector<std::string> caught_;
        bool done_ = false;

    };


}  // namespace tracker::control


