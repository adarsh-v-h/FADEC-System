#pragma once

struct EngineState {
    double rpm = 0.0;
    double fuelFlow = 0.0;
    double egt = 0.0;
};

class EngineModel {
public:
    EngineModel();
    void update(double fuelCommand, double dt);
    [[nodiscard]] const EngineState& getState() const;
    void reset();
private:
    EngineState _state;
};