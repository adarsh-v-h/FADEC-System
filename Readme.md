# Software-Defined FADEC Simulation (Real-Time Control System)

## Overview

This project implements a **software-defined FADEC (Full Authority Digital Engine Control)** system in C++, simulating a **real-time closed-loop engine control system with human input**.

Unlike basic simulations, this system models:
- Dynamic engine physics
- Feedback control (PID + Feedforward)
- Actuator constraints (rate limiting)
- Safety mechanisms (EGT-based limiting)
- Real-time user interaction (keyboard throttle)

This is not just a simulation — it is a **control stack prototype**.

---

## What This Project Demonstrates

- Closed-loop control systems
- Real-time system behavior
- Control + physics interaction
- Constraint-based control (safety & limits)
- State-machine-driven system design
- Human-in-the-loop control

---

## System Architecture
User Input → FADEC Controller → Actuator → Engine Model → Sensors → FADEC

---


### Components:

---

### 1. Human Input Layer
- Real-time keyboard input (`w` / `s`)
- Controls throttle (0.0 – 1.0)
- Non-blocking terminal input (raw mode)

---

### 2. FADEC Controller

Core brain of the system.

#### Features:
- State machine:
  - OFF
  - STARTING
  - RUNNING
  - SHUTDOWN
  - FAILURE

- Control logic:
  - PID controller (feedback)
  - Feedforward fuel estimation
  - Throttle smoothing
  - Target RPM mapping (idle → max)

- Safety:
  - EGT-based derating
  - Failure shutdown on extreme conditions

---

### 3. Fuel Actuator

Simulates real actuator constraints:
- Rate limiting (prevents instant fuel jumps)
- Enforces physical realism

---

### 4. Engine Model

Simulates engine physics:

#### Inputs:
- Fuel flow

#### Outputs:
- RPM
- Exhaust Gas Temperature (EGT)
- Fuel flow state

#### Behavior:
- Torque-based dynamics
- Friction and load resistance
- Thermal response with lag

---

### 5. Telemetry (Live Output)

Real-time HUD showing:
- RPM
- Fuel flow
- EGT
- Throttle position

Updated continuously during simulation.

---

## Key Concepts Implemented

### Closed-Loop Control
System continuously adjusts fuel to minimize RPM error.

---

### Feedforward + Feedback
- Feedforward estimates required fuel
- PID corrects deviations

---

### Actuator Constraints
Fuel cannot change instantly → realistic response curve.

---

### State Machine Control
Different behavior based on engine state.

---

### Safety Control
EGT limits dynamically reduce performance to prevent failure.

---

### Real-Time Interaction
User directly influences system behavior during runtime.

---

## How to Run

### Build:
```bash
mkdir build && cd build
cmake ..
make
```
Run:
```bash
./FADEC
```

---

## Controls
| Key | Action            |
| --- | ----------------- |
| `w` | Increase throttle |
| `s` | Decrease throttle |
| `q` | Quit              |

---

## Example Behavior
- Gradual RPM rise with throttle
- Smooth acceleration (rate-limited fuel)
- Slight overshoot followed by stabilization
- EGT increases with load
- System reacts to disturbances and limits

---

## Author
Adarsh V H