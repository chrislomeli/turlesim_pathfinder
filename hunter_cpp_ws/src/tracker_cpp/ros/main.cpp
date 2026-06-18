// Entry point for the real hunt on turtlesim. (Spec: tracker_pkg/ros/main.py.)
//
// Run turtlesim in one terminal:
//     ros2 run turtlesim turtlesim_node
// then this node:
//     ros2 run tracker_cpp hunter
//
// RosTurtleIO is the only ROS-aware object; Hunter drives the hunt off the pose
// subscription, and rclcpp::spin owns the loop (the C++ twin of rclpy.spin / the
// sim demo's asyncio.run).
//
// >>> THIS FILE IS THE SPEC FOR YOUR Hunter <<<
// The three Hunter calls below are the entire public interface main needs:
//
//   1. tracker::app::Hunter hunter(io, config);   // ctor: (TurtleIO&, const Config&)
//   2. hunter.spawn_targets(6, rng);              // (int n, std::mt19937& rng)
//   3. (nothing else) — on the real robot main does NOT poll `done`; the pose
//      subscription drives Hunter::on_pose, which issues commands and kills.
//      `done`/`caught` are only read by the offline sim's until-loop, so the ROS
//      path doesn't need them. Write Hunter to satisfy exactly these two calls.
//
// LIFETIME — why the declaration order matters:
//   `io` (a shared_ptr<Node>) is declared before `hunter`, so `hunter` is
//   destroyed FIRST. Hunter's constructor handed `this` to io.subscribe_pose as a
//   capturing callback; by destroying Hunter before the node (and only after spin
//   returns), that callback can never fire at a dangling Hunter. This is the
//   concrete reason Hunter is non-movable — see its header.

#include <memory>
#include <random>

#include <rclcpp/rclcpp.hpp>

#include "app/config.hpp"
#include "app/Hunter.hpp"   // <-- YOUR FILE: tracker::app::Hunter
#include "ros_turtle_io.hpp"

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);

    auto io = std::make_shared<tracker::ros::RosTurtleIO>();
    if (!io->wait_ready()) {
        RCLCPP_ERROR(io->get_logger(), "turtlesim /spawn and /kill never came up; is it running?");
        rclcpp::shutdown();
        return 1;
    }

    const tracker::app::Config config{};   // all defaults; validated inside build_world()
    tracker::app::Hunter hunter(*io, config);

    std::random_device rd;
    std::mt19937 rng(rd());
    hunter.spawn_targets(6, rng);

    rclcpp::spin(io);    // executor drives Hunter::on_pose via the pose subscription
    rclcpp::shutdown();
    return 0;
}
