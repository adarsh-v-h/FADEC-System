#include "../../include/core/EngineModel.hpp"

EngineModel::EngineModel() {
    reset();
}

void EngineModel::reset() {
    _state = EngineState{};
}

void EngineModel::update(const double fuelCommand,const double dt) {
    // dt tells how often your controller reacts to reality
    // change in fuel flow
    constexpr double fuelLag = 0.2; // this is how fast the fuel change is brought to effect
    _state.fuelFlow += (fuelCommand - _state.fuelFlow) * (dt/fuelLag);
    // change is torque
    const double fuelTorque = _state.fuelFlow * 40.0;
    const double frictionTorque = _state.rpm * 1.0+5.0; // this adds resistance to our RPM, as we increase fuel to make RPM higher, we also end up increasing friction, and therefore slowing RPM growth rate.
    // therefor because of this we get "Strong push initially → slows down near target → creeps toward equilibrium"
    const double netTorque = fuelTorque - frictionTorque;
    // change in RPM
    constexpr double inertia = 0.1;
    const double drpm = (netTorque/inertia)*dt;
    _state.rpm += drpm;
    _state.rpm = _state.rpm<0.0 ? 0:_state.rpm;
    // change in heat
    constexpr double maxTemp = 900.0;
    constexpr double baseTemp = 50.0;
    const double load = _state.fuelFlow / 100.0;
    const double targetTemp = baseTemp + load*(maxTemp-baseTemp);
    constexpr double thermalLag = 0.01;
    _state.egt += (targetTemp-_state.egt)* thermalLag;
}

const EngineState& EngineModel::getState() const {
    return _state;
}

