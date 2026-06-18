// Definitions for ros_turtle_io.hpp. (Spec: tracker_pkg/ros/turtle_io.py.)
//
// Read this as your rclcpp ↔ rclpy cheat-sheet — each method is annotated with
// the Python line it ports. The shape is identical to the sim backend's, except
// the values cross a real wire (DDS) instead of an in-process function call.

#include "ros_turtle_io.hpp"

#include <chrono>
#include <utility>  // std::move

#include "geometry/vec2.hpp"

namespace tracker::ros {

using namespace std::chrono_literals;

// Python: super().__init__(node_name); self._spawn = self.create_client(Spawn, "/spawn"); ...
RosTurtleIO::RosTurtleIO(const std::string& node_name)
    : rclcpp::Node(node_name) {
    spawn_ = create_client<turtlesim::srv::Spawn>("/spawn");
    kill_ = create_client<turtlesim::srv::Kill>("/kill");
}

// Python: self._spawn.wait_for_service(timeout_sec=timeout); self._kill.wait_for_service(...)
bool RosTurtleIO::wait_ready(std::chrono::seconds timeout) {
    return spawn_->wait_for_service(timeout) && kill_->wait_for_service(timeout);
}

// Python:
//   def _on_msg(msg): callback(Pose2D(Vec2(msg.x, msg.y), msg.theta))
//   self.create_subscription(Pose, f"/{name}/pose", _on_msg, 10)
void RosTurtleIO::subscribe_pose(const std::string& name,
                                 std::function<void(const geometry::Pose2D&)> callback) {
    auto on_msg = [callback = std::move(callback)](turtlesim::msg::Pose::SharedPtr msg) {
        // The boundary conversion: turtlesim Pose -> core Pose2D. Nothing above
        // ever sees the ROS message type. (turtlesim's Pose carries velocities
        // too; the controller never needs them, so we drop them — exactly the
        // fields Pose2D omits.)
        callback(geometry::Pose2D{geometry::Vec2{msg->x, msg->y}, msg->theta});
    };
    // Depth-10 keep-last QoS, matching the Python `10`. Hold the handle in subs_
    // so the subscription outlives this call (a dropped handle = no callbacks).
    subs_.push_back(
        create_subscription<turtlesim::msg::Pose>("/" + name + "/pose", 10, std::move(on_msg)));
}

// Python:
//   pub = self._pubs.get(name) or self.create_publisher(Twist, f"/{name}/cmd_vel", 10)
//   twist.linear.x = command.linear; twist.angular.z = command.angular; pub.publish(twist)
void RosTurtleIO::command(const std::string& name, const control::Command& command) {
    auto it = pubs_.find(name);
    if (it == pubs_.end()) {
        it = pubs_.emplace(name,
                           create_publisher<geometry_msgs::msg::Twist>("/" + name + "/cmd_vel", 10))
                 .first;
    }
    geometry_msgs::msg::Twist twist;          // Command -> Twist here
    twist.linear.x = command.linear;
    twist.angular.z = command.angular;
    it->second->publish(twist);
}

// Python:
//   req = Spawn.Request(); req.x, req.y, req.theta, req.name = x, y, theta, name
//   self._spawn.call_async(req); return name
std::string RosTurtleIO::spawn(double x, double y, double theta, const std::string& name) {
    auto req = std::make_shared<turtlesim::srv::Spawn::Request>();
    req->x = static_cast<float>(x);          // turtlesim's Spawn fields are float32
    req->y = static_cast<float>(y);
    req->theta = static_cast<float>(theta);
    req->name = name;
    spawn_->async_send_request(req);          // fire-and-forget; future intentionally dropped
    return name;                              // we always pass a name, so we can trust it
}

// Python: req = Kill.Request(); req.name = name; self._kill.call_async(req)
void RosTurtleIO::kill(const std::string& name) {
    auto req = std::make_shared<turtlesim::srv::Kill::Request>();
    req->name = name;
    kill_->async_send_request(req);           // fire-and-forget; belief updated upstream
}

}  // namespace tracker::ros
