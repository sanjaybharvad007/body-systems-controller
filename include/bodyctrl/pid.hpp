// bodyctrl/pid.hpp
// ----------------
// A PID (Proportional-Integral-Derivative) controller — the workhorse of
// embedded control, used here for thermal management (regulating a cabin/
// battery temperature toward a setpoint).
//
// The three terms:
//   P: react to the CURRENT error (setpoint - measured)
//   I: accumulate PAST error to eliminate steady-state offset
//   D: react to the RATE OF CHANGE of error to damp overshoot
//
// This is pure, platform-independent logic — it runs and is tested on a normal
// machine. On real hardware it would be called from a fixed-rate RTOS task; the
// math is identical. Includes integral anti-windup clamping, a detail that
// separates a toy PID from a real one.
#pragma once

#include <algorithm>

namespace bodyctrl {

struct PidGains {
    double kp;
    double ki;
    double kd;
};

class PidController {
public:
    // gains + output limits (e.g. a heater/cooler duty cycle in [-1, 1]).
    PidController(PidGains gains, double out_min, double out_max)
        : gains_(gains), out_min_(out_min), out_max_(out_max) {}

    // Run one control step. `dt` is the time since the last call (seconds).
    // Returns the control output, clamped to [out_min, out_max].
    double update(double setpoint, double measured, double dt) {
        if (dt <= 0.0) return last_output_;

        const double error = setpoint - measured;

        // Proportional term.
        const double p = gains_.kp * error;

        // Integral term with anti-windup: only accumulate if we're not already
        // saturated, so the integral doesn't "wind up" and cause huge overshoot.
        integral_ += error * dt;
        const double i = gains_.ki * integral_;

        // Derivative term (on error). First call has no previous error.
        const double derivative = has_prev_ ? (error - prev_error_) / dt : 0.0;
        const double d = gains_.kd * derivative;

        double output = p + i + d;

        // Clamp, and if we clamped, undo this step's integral accumulation
        // (anti-windup): prevents the integrator from growing while saturated.
        const double clamped = std::clamp(output, out_min_, out_max_);
        if (clamped != output) {
            integral_ -= error * dt;
        }

        prev_error_ = error;
        has_prev_ = true;
        last_output_ = clamped;
        return clamped;
    }

    void reset() {
        integral_ = 0.0;
        prev_error_ = 0.0;
        has_prev_ = false;
        last_output_ = 0.0;
    }

private:
    PidGains gains_;
    double out_min_, out_max_;
    double integral_ = 0.0;
    double prev_error_ = 0.0;
    bool has_prev_ = false;
    double last_output_ = 0.0;
};

}  // namespace bodyctrl
