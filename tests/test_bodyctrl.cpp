// tests/test_bodyctrl.cpp
// Verifies the control logic behaves correctly — the part that matters and
// that runs anywhere (no hardware needed).
#include "bodyctrl/pid.hpp"
#include "bodyctrl/lighting_fsm.hpp"
#include "bodyctrl/door_controller.hpp"

#include <cmath>
#include <iostream>

using namespace bodyctrl;

namespace {
int run = 0, passed = 0;
void check(bool c, const char* name) {
    ++run;
    if (c) { ++passed; std::cout << "  [PASS] " << name << "\n"; }
    else    { std::cout << "  [FAIL] " << name << "\n"; }
}
}  // namespace

int main() {
    std::cout << "Running body-systems-controller tests...\n";

    // ---------- PID: should drive a simulated plant to the setpoint ----------
    {
        // Simple thermal plant: temperature moves toward ambient + heater effect.
        PidController pid({/*kp*/0.8, /*ki*/0.3, /*kd*/0.05}, -1.0, 1.0);
        double temp = 20.0;         // current temperature (C)
        const double setpoint = 25.0;
        const double dt = 0.1;

        for (int i = 0; i < 500; ++i) {
            double u = pid.update(setpoint, temp, dt);   // control output [-1,1]
            // Plant model: heater adds heat, plus passive drift toward 20C.
            temp += (u * 2.0 - (temp - 20.0) * 0.1) * dt;
        }
        check(std::fabs(temp - setpoint) < 0.5, "PID regulates temp to setpoint");
    }

    // PID anti-windup: output stays within limits even with a huge error.
    {
        PidController pid({5.0, 5.0, 0.0}, -1.0, 1.0);
        double out = pid.update(1000.0, 0.0, 0.1);   // enormous error
        check(out <= 1.0 && out >= -1.0, "PID output respects saturation limits");
    }

    // ---------- Lighting FSM ----------
    {
        LightingFsm fsm;
        check(fsm.state() == LightState::Off, "FSM starts Off");

        fsm.dispatch(LightEvent::AmbientDark);
        check(fsm.state() == LightState::Headlights, "dark -> headlights");

        fsm.dispatch(LightEvent::HighBeamToggle);
        check(fsm.state() == LightState::HighBeam, "toggle -> high beam");

        // Hazard overrides from any state, then restores previous.
        fsm.dispatch(LightEvent::HazardPressed);
        check(fsm.state() == LightState::Hazard, "hazard overrides");
        fsm.dispatch(LightEvent::HazardCleared);
        check(fsm.state() == LightState::HighBeam, "hazard clears back to prior state");

        fsm.dispatch(LightEvent::PowerOff);
        check(fsm.state() == LightState::Off, "power off -> Off from anywhere");
    }

    // ---------- Door controller + safety interlocks ----------
    {
        DoorController door(0.25);   // 25% travel per step

        // Normal open: reaches fully open after enough steps.
        for (int i = 0; i < 10; ++i) door.step(DoorCommand::Open);
        check(std::fabs(door.position() - 1.0) < 1e-9, "door opens fully");

        // Interlock: won't move while vehicle is moving.
        door.set_vehicle_moving(true);
        auto s = door.step(DoorCommand::Close);
        check(s.blocked && s.reason == "vehicle in motion",
              "interlock blocks motion when vehicle moving");
        check(std::fabs(door.position() - 1.0) < 1e-9, "door didn't move while blocked");

        // Interlock: won't open into an obstruction.
        door.set_vehicle_moving(false);
        door.set_obstruction(true);
        auto s2 = door.step(DoorCommand::Open);
        check(s2.blocked && s2.reason == "obstruction detected",
              "interlock blocks open on obstruction");
    }

    std::cout << "\n" << passed << "/" << run << " tests passed\n";
    return passed == run ? 0 : 1;
}
