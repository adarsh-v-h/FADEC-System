#include "../../include/core/FADECController.hpp"
#include <algorithm>

void FADECController::reset() {
    pid_.reset();
    actuator_.reset();
    state_ = FADECState::OFF;
}

FADECController::FADECController()
    : pid_(0.5, 0.02, 0.05, 0.0, 45.0),
      actuator_(50.0),
      state_(FADECState::OFF) {}

double FADECController::update(const double throttle,
                               const EngineState& engine,
                               const double dt) {
    if (!filterInitialized_) {
        filteredRPM_ = engine.rpm;
        filteredEGT_ = engine.egt;
        filterInitialized_ = true;
    }
    constexpr double alpha = 0.1;
    filteredRPM_ += alpha * (engine.rpm - filteredRPM_);
    filteredEGT_ += alpha * (engine.egt - filteredEGT_);
    const FADECState oldState = state_;
    switch (state_) {
        case FADECState::OFF:
            if (throttle > 0.1) {
                state_ = FADECState::STARTING;
            }
            break;

        case FADECState::STARTING:
            if (filteredRPM_ > 300 && filteredEGT_ > 100) {
                state_ = FADECState::RUNNING;
            }
            break;

        case FADECState::RUNNING:
            if (throttle < 0.05) {
                state_ = FADECState::SHUTDOWN;
            }
            break;

        case FADECState::SHUTDOWN:
            if (filteredRPM_ < 10) {
                state_ = FADECState::OFF;
            }
            break;

        case FADECState::FAILURE:
            break;
    }
    const bool enteredStarting = (oldState != state_ && state_ == FADECState::STARTING);
    // bool enteredRunning  = (oldState != state_ && state_ == FADECState::RUNNING);
    if (filteredEGT_ > 200) {
        state_ = FADECState::FAILURE;
    }
    if (state_ == FADECState::OFF) {
        pid_.reset();
        return 0.0;
    }else if (state_ == FADECState::STARTING) {
        double fuel = 5.0;  // baseline
        fuel += filteredRPM_ * 0.02;
        fuel = std::min(fuel, 10.0);
        if (enteredStarting) {
            pid_.reset();
            smoothedThrottle_ = 0.0; // avoid a jump on entry
        }
        return actuator_.update(fuel, dt);
    }else if (state_ == FADECState::RUNNING) {
        constexpr double maxFuel = 45.0;
        constexpr double maxAchievableRPM = (maxFuel * 40.0) - 5.0;
        constexpr double egtSoftLimit = 750.0;
        constexpr double egtHardLimit = 850.0;
        constexpr double throttleRate = 2.0;
        smoothedThrottle_ += (throttle - smoothedThrottle_) * dt * throttleRate;
        // double targetRPM = std::min(smoothedThrottle_ * 900.0, maxAchievableRPM);
        double targetRPM =std::min(200.0 + smoothedThrottle_ * (900.0 - 200.0),
             maxAchievableRPM);
        if (filteredEGT_ > egtSoftLimit) {
            double reduction = (filteredEGT_ - egtSoftLimit) / (egtHardLimit - egtSoftLimit);
            reduction = std::clamp(reduction, 0.0, 1.0);
            targetRPM *= (1.0 - reduction);
        }
        const double baseFuel = (targetRPM + 5) / 40.0;
        const double control = pid_.update(targetRPM, filteredRPM_, dt);
        double commandedFuel = baseFuel + control;
        commandedFuel = std::clamp(commandedFuel, 0.0, maxFuel);
        return actuator_.update(commandedFuel, dt);
    }else if (state_ == FADECState::SHUTDOWN || state_ == FADECState::FAILURE) {
        return actuator_.update(0.0, dt);
    }else {
        return 0.0;
    }
}