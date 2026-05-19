#include "../../include/core/PIDController.hpp"
#include <algorithm>

PIDController::PIDController(const double kp,const  double ki,const  double kd,
                             const double outMin,const  double outMax)
    : kp_(kp), ki_(ki), kd_(kd),
      outMin_(outMin), outMax_(outMax) {}

double PIDController::update(const double setpoint, const double measured, const double dt) {
    const double error = setpoint - measured;
    // Derivative (avoid spike on first run)
    double derivative = 0.0;
    if (!firstUpdate_) {
        derivative = (error - prevError_) / dt;
    } else {
        firstUpdate_ = false;
    }
    // Raw output (before clamp)
    const double raw = kp_ * error + ki_ * integral_ + kd_ * derivative;
    // Anti-windup (your logic, cleaner form)
    if (raw < outMax_ || error < 0) {
        integral_ += error * dt;
    }
    prevError_ = error;
    const double output = kp_ * error + ki_ * integral_ + kd_ * derivative;
    return std::clamp(output, outMin_, outMax_);
}

void PIDController::reset() {
    integral_ = 0.0;
    prevError_ = 0.0;
    firstUpdate_ = true;
}