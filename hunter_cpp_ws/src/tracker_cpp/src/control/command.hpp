// A velocity command in the turtle's body frame — the output of the controller.
//
// C++ twin of the Python `Command` frozen dataclass. It's a pure value: just two
// numbers bundled with names, no behaviour. So it's a plain `struct` (a class
// whose members default to public) used as an aggregate — no constructor needed,
// you build one with `Command{linear, angular}`.
//
// At the future ROS boundary this maps onto a Twist: linear -> twist.linear.x,
// angular -> twist.angular.z.

#pragma once

namespace tracker::control {
    struct Command {
        double linear; // forward speed, units/s
        double angular; // yaw rate, rad/s (positive = counter-clockwise)
    };
} // namespace tracker::control
