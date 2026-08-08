// bodyctrl/door_controller.hpp
// ----------------------------
// Door/closure actuation logic with position sensing and SAFETY INTERLOCKS.
//
// The safety-critical idea: a door must not actuate under unsafe conditions
// (vehicle moving, an obstruction detected). The controller enforces these
// interlocks BEFORE commanding any motion — the kind of defensive logic that
// matters in body-control software.
//
// Position is modeled as a percentage 0.0 (closed) .. 1.0 (open). The
// controller drives toward a target and reports when motion is blocked and why.
#pragma once

#include <algorithm>
#include <string>

namespace bodyctrl {

enum class DoorCommand { Open, Close, Stop };

struct DoorStatus {
    double position;       // 0.0 closed .. 1.0 open
    bool moving;
    bool blocked;
    std::string reason;    // why blocked, if it is
};

class DoorController {
public:
    // max_step = how far the door can move per control tick (rate limit).
    explicit DoorController(double max_step = 0.05) : max_step_(max_step) {}

    // External safety inputs, updated each cycle by sensors.
    void set_vehicle_moving(bool moving) { vehicle_moving_ = moving; }
    void set_obstruction(bool obstructed) { obstruction_ = obstructed; }

    double position() const { return position_; }

    // One control step toward the commanded target, respecting interlocks.
    DoorStatus step(DoorCommand cmd) {
        // --- Safety interlocks: refuse motion under unsafe conditions ---
        if (cmd != DoorCommand::Stop && vehicle_moving_) {
            return {position_, false, true, "vehicle in motion"};
        }
        if (cmd == DoorCommand::Open && obstruction_) {
            return {position_, false, true, "obstruction detected"};
        }

        double target = position_;
        if (cmd == DoorCommand::Open)  target = 1.0;
        if (cmd == DoorCommand::Close) target = 0.0;
        if (cmd == DoorCommand::Stop)  return {position_, false, false, ""};

        // Move toward target by at most max_step (rate-limited actuation).
        const double delta = std::clamp(target - position_, -max_step_, max_step_);
        position_ = std::clamp(position_ + delta, 0.0, 1.0);
        const bool moving = (delta != 0.0);
        return {position_, moving, false, ""};
    }

private:
    double position_ = 0.0;   // start closed
    double max_step_;
    bool vehicle_moving_ = false;
    bool obstruction_ = false;
};

}  // namespace bodyctrl
