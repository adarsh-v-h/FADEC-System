#pragma once
#include "FuelActuator.hpp"
#include "PIDController.hpp"
#include "EngineModel.hpp" // for EngineState

enum class FADECState {
    OFF,
    STARTING,
    RUNNING,
    SHUTDOWN,
    FAILURE
};
class FADECController {
public:
    FADECController();
    double update(double throttle, const EngineState& engine, double dt);
    void reset();

private:
    PIDController pid_;
    FuelActuator actuator_;
    FADECState state_;
    double smoothedThrottle_ = 0.0;
    FADECState prevState_ = FADECState::OFF;
    double filteredRPM_ = 0.0;
    double filteredEGT_ = 0.0;
    bool filterInitialized_ = false;
};