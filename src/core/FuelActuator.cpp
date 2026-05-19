#include "../../include/core/FuelActuator.hpp"
#include <algorithm>

FuelActuator::FuelActuator(const double maxRate)
    : maxRate_(maxRate) {}
double FuelActuator::update(const double command,const double dt) {
    const double maxDelta = maxRate_ * dt;
    double delta = command - prevFuel_;
    delta = std::clamp(delta, -maxDelta, maxDelta);
    prevFuel_ += delta;
    prevFuel_ = std::max(0.0, prevFuel_);
    return prevFuel_;
}

void FuelActuator::reset() {
    prevFuel_ = 0.0;
}