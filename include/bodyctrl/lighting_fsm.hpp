// bodyctrl/lighting_fsm.hpp
// -------------------------
// A finite state machine (FSM) for vehicle lighting control. FSMs are the
// standard way embedded systems manage mode/behavior without race conditions:
// every input maps to a well-defined transition, so the system is always in
// exactly one known state.
//
// States model common lighting modes; events (inputs) drive transitions. The
// transition table is explicit and total, so there are no undefined cases —
// which is how you get "handles N configurations with no race conditions."
#pragma once

namespace bodyctrl {

enum class LightState {
    Off,
    DaytimeRunning,   // DRLs on
    Headlights,       // low beams
    HighBeam,
    Hazard,           // all indicators flashing
};

enum class LightEvent {
    PowerOff,
    AmbientDark,      // light sensor says it's dark
    AmbientBright,
    HighBeamToggle,
    HazardPressed,
    HazardCleared,
};

class LightingFsm {
public:
    LightState state() const { return state_; }

    // Apply an event and transition. Returns the new state.
    // The table is explicit: every (state, event) pair has a defined result,
    // defaulting to "no change" so there are never undefined transitions.
    LightState dispatch(LightEvent ev) {
        // Hazard is a high-priority override from any state.
        if (ev == LightEvent::HazardPressed) {
            prev_before_hazard_ = state_;
            state_ = LightState::Hazard;
            return state_;
        }
        if (ev == LightEvent::HazardCleared && state_ == LightState::Hazard) {
            state_ = prev_before_hazard_;
            return state_;
        }
        if (ev == LightEvent::PowerOff) {
            state_ = LightState::Off;
            return state_;
        }

        switch (state_) {
            case LightState::Off:
                if (ev == LightEvent::AmbientDark) state_ = LightState::Headlights;
                else if (ev == LightEvent::AmbientBright) state_ = LightState::DaytimeRunning;
                break;
            case LightState::DaytimeRunning:
                if (ev == LightEvent::AmbientDark) state_ = LightState::Headlights;
                break;
            case LightState::Headlights:
                if (ev == LightEvent::AmbientBright) state_ = LightState::DaytimeRunning;
                else if (ev == LightEvent::HighBeamToggle) state_ = LightState::HighBeam;
                break;
            case LightState::HighBeam:
                if (ev == LightEvent::HighBeamToggle) state_ = LightState::Headlights;
                break;
            case LightState::Hazard:
                break;  // only HazardCleared (handled above) leaves hazard
        }
        return state_;
    }

private:
    LightState state_ = LightState::Off;
    LightState prev_before_hazard_ = LightState::Off;
};

}  // namespace bodyctrl
