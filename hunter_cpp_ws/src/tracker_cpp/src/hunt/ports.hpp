// The I/O boundary — everything the hunt needs from the outside world, expressed
// purely in core values (Pose2D in, Command out). The offline Sim and the real
// ROS node each IMPLEMENT this; nothing above it knows which one it's talking to.
//
// Python used a `Protocol` (structural/duck typing). The C++ equivalent for a
// boundary whose concrete type is chosen at RUNTIME — Sim vs ROS, held behind a
// `TurtleIO&` or `std::unique_ptr<TurtleIO>` without the caller knowing which —
// is an ABSTRACT BASE CLASS:
//
//   * every method is pure virtual  (`= 0`)  — no implementation here, this is
//     just the contract; the backends supply the bodies.
//   * a virtual destructor          — so `delete`-ing through a `TurtleIO*`
//     runs the real backend's destructor. Forgetting this is the classic leak.
//   * no data members               — an interface owns nothing.
//
// (The compile-time alternative would be a template + C++20 `concept`. We don't
// use it because the Sim-vs-ROS choice is a runtime/link decision, and we want
// to store the boundary behind a base reference.)

#pragma once

#include <functional>  // std::function
#include <string>      // std::string

#include "geometry/pose2d.hpp"
#include "control/command.hpp"

namespace tracker::hunt {

class TurtleIO {
public:
    // Polymorphic base ⇒ virtual destructor. `= default` because the interface
    // itself has nothing to clean up; the backends' destructors do the work.
    virtual ~TurtleIO() = default;

    // Deliver `name`'s pose as a Pose2D to `callback` as each new one arrives.
    // The Python `Callable[[Pose2D], None]` maps to std::function<void(const Pose2D&)>.
    virtual void subscribe_pose(const std::string &name,
                                std::function<void(const geometry::Pose2D &)> callback) = 0;

    // Send a body-frame velocity command (latched until the next one).
    virtual void command(const std::string& name, const control::Command& command) = 0;

    // Create a turtle; return its actual name (the backend may rename it).
    [[nodiscard]] virtual std::string spawn(double x, double y, double theta,
                                            const std::string& name) = 0;

    // Remove a turtle. Fire-and-forget.
    virtual void kill(const std::string& name) = 0;

protected:
    // An interface shouldn't be copied/sliced as a value. Protect the special
    // members so only derived classes invoke them. (Declaring the destructor
    // already suppresses the implicit moves; these spell the intent out.)
    TurtleIO() = default;
    TurtleIO(const TurtleIO&) = default;
    TurtleIO& operator=(const TurtleIO&) = default;
};

}  // namespace tracker::hunt
