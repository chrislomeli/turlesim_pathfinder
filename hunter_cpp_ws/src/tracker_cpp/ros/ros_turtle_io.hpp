// The ROS2 backend for TurtleIO — the only ROS-aware object in the program.
// (Spec: tracker_pkg/ros/turtle_io.py — RosTurtleIO.)
//
// It converts ROS messages <-> core values AT THE WIRE, so nothing above it ever
// sees a Twist or a turtlesim Pose. Everything inside the hunt speaks Pose2D and
// Command; this class is where those cross the boundary to/from rclcpp.
//
// TWO BASE CLASSES, on purpose — this mirrors the Python, where RosTurtleIO(Node)
// both *is* a node and *satisfies* the TurtleIO duck-type:
//
//   * public rclcpp::Node        — so it owns publishers/subscriptions/clients and
//                                  rclcpp::spin() can drive it (the rclpy.spin(io)).
//   * public tracker::hunt::TurtleIO — so a Hunter holding a `TurtleIO&` can call
//                                  subscribe_pose/command/spawn/kill on it without
//                                  knowing it's ROS (the same hunt runs on the Sim).
//
// Create it as a std::shared_ptr (rclcpp::spin needs a Node::SharedPtr); pass the
// dereferenced node to Hunter as a TurtleIO&. See main.cpp for the wiring.

#pragma once

#include <chrono>         // std::chrono::seconds (wait_ready timeout)
#include <functional>     // std::function
#include <string>         // std::string
#include <unordered_map>  // publisher cache, keyed by turtle name
#include <vector>         // subscription handles kept alive

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <turtlesim/msg/pose.hpp>
#include <turtlesim/srv/spawn.hpp>
#include <turtlesim/srv/kill.hpp>

#include "geometry/pose2d.hpp"
#include "control/command.hpp"
#include "hunt/ports.hpp"

namespace tracker::ros {

class RosTurtleIO : public rclcpp::Node, public hunt::TurtleIO {
public:
    explicit RosTurtleIO(const std::string& node_name = "turtle_hunter");

    // Block until /spawn and /kill exist — call once before spawn_targets, the
    // C++ twin of the Python wait_ready(). Returns true if both came up in time.
    bool wait_ready(std::chrono::seconds timeout = std::chrono::seconds(5));

    // --- TurtleIO overrides (the boundary) ---------------------------------
    // `override` makes the compiler verify each one really matches a base virtual
    // — a typo'd signature becomes a hard error instead of a silent new method.

    // Subscribe to /<name>/pose; convert each turtlesim Pose -> Pose2D and hand it
    // to `callback`. This is the edge where ROS Pose becomes a core value.
    void subscribe_pose(const std::string& name,
                        std::function<void(const geometry::Pose2D&)> callback) override;

    // Publish `command` as a Twist on /<name>/cmd_vel (Command -> Twist here).
    // Lazily creates and caches one publisher per turtle.
    void command(const std::string& name, const control::Command& command) override;

    // Call /spawn (fire-and-forget). We always pass a name, so we can return it
    // immediately without waiting on the service response — matching the Python.
    std::string spawn(double x, double y, double theta, const std::string& name) override;

    // Call /kill (fire-and-forget).
    void kill(const std::string& name) override;

private:
    // One cmd_vel publisher per turtle, created on first command() to that name.
    std::unordered_map<std::string, rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr> pubs_;
    // Subscriptions must be kept alive or rclcpp drops them; stash them here.
    std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
    rclcpp::Client<turtlesim::srv::Spawn>::SharedPtr spawn_;
    rclcpp::Client<turtlesim::srv::Kill>::SharedPtr kill_;
};

}  // namespace tracker::ros
