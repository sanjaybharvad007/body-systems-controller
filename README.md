<div align="center">

# 🚗 body-systems-controller

**Vehicle body-systems control logic in modern C++.**

PID thermal regulation · lighting state machine · door actuation with safety interlocks.

`C++17` · `embedded control` · `state machines`

</div>

---

## What this is (and what it isn't)

This repository contains the **platform-independent control logic** for a
vehicle body-systems controller — the algorithms that would run on an ARM
Cortex-M microcontroller in a real vehicle, written so they **compile, run, and
are unit-tested on any machine**.

**What's here (real, tested):**
- A **PID controller** for thermal management, with integral anti-windup
- A **lighting finite state machine** (DRL / headlights / high-beam / hazard)
  with a total, race-free transition table
- A **door/closure controller** with position sensing and **safety interlocks**

**What's not here (requires hardware):** the CAN/LIN bus drivers, RTOS task
scheduling, and HIL (hardware-in-the-loop) test rig are hardware-specific and
would run on the target board and a bench setup. The logic in this repo is
written to be called from those layers; keeping it hardware-independent is what
makes it testable — and is good embedded practice (separate policy from
hardware).

Being explicit about this boundary is intentional: it's exactly the separation
of concerns a body-controls interviewer looks for.

---

## The modules

### PID thermal controller (`pid.hpp`)
Classic P-I-D control with **anti-windup** — the integral term stops
accumulating when the output saturates, preventing overshoot. The test drives a
simulated thermal plant and confirms it converges to the setpoint.

### Lighting state machine (`lighting_fsm.hpp`)
An explicit FSM: every `(state, event)` pair has a defined transition, so there
are no undefined cases or races. Hazard is a priority override that restores the
previous state when cleared.

### Door controller (`door_controller.hpp`)
Rate-limited actuation toward a target position, with **safety interlocks** that
refuse motion when the vehicle is moving or an obstruction is detected — the
motion command is checked against safety inputs *before* any actuation.

---

## Build & test

```bash
cmake -S . -B build && cmake --build build
cd build && ctest --output-on-failure

# or directly:
g++ -std=c++17 -Wall -Wextra -O2 -Iinclude tests/test_bodyctrl.cpp -o test && ./test
```

All 12 tests pass, including a closed-loop PID simulation and the door
safety-interlock cases.

---

## Structure

```
body-systems-controller/
├── include/bodyctrl/
│   ├── pid.hpp              # PID thermal controller (anti-windup)
│   ├── lighting_fsm.hpp     # lighting state machine
│   └── door_controller.hpp  # door actuation + safety interlocks
├── tests/test_bodyctrl.cpp
└── CMakeLists.txt
```

---

## Toward the full embedded system

Honest next steps that would take this onto real hardware:

- Port to an ARM Cortex-M target (e.g. STM32) and call the logic from
  fixed-rate RTOS tasks
- Add CAN/LIN drivers for body sub-system coordination
- Build a HIL test rig to validate against simulated sensor/actuator signals
- Fixed-point math where an FPU isn't available
