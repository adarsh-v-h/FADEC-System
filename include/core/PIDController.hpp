#pragma once

class PIDController {
public:
    PIDController(double kp, double ki, double kd,
                  double outMin, double outMax);
    double update(double setpoint, double measured, double dt);
    void reset();
private:
    double kp_, ki_, kd_;
    double outMin_, outMax_;
    double integral_ = 0.0;
    double prevError_ = 0.0;
    bool firstUpdate_ = true;
};