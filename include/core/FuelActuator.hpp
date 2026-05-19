#pragma once

class FuelActuator {
public:
    FuelActuator(double maxRate);
    double update(double command, double dt);
    void reset();
private:
    double maxRate_;
    double prevFuel_ = 0.0;
};