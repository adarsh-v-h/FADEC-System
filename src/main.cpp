#include "../include/core/EngineModel.hpp"
#include "../include/core/FADECController.hpp"
#include <iostream>
#include <algorithm>
#include <termios.h>
#include <unistd.h>
#include <fcntl.h>
#include <csignal>
#include <chrono>
#include <thread>
#include <random>
constexpr double dt = 0.005;
termios orig_termios;

void disableRawMode() {
    tcsetattr(STDIN_FILENO, TCSANOW, &orig_termios);
}

void enableRawMode() {
    tcgetattr(STDIN_FILENO, &orig_termios);
    termios raw = orig_termios;
    raw.c_lflag &= ~(ICANON | ECHO);   // no buffering, no echo
    raw.c_cc[VMIN] = 0;                // non-blocking
    raw.c_cc[VTIME] = 0;
    tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    fcntl(STDIN_FILENO, F_SETFL, O_NONBLOCK);
}

void signalHandler(int) {
    disableRawMode();
    std::_Exit(0);
}

int main() {
    EngineModel engine;
    FADECController fadec;
    double time = 0.0;
    int step = 0;
    double throttle = 0.0;
    std::default_random_engine rng(std::random_device{}());
    std::normal_distribution<double> rpmNoise(0.0, 2.0);
    std::normal_distribution<double> egtNoise(0.0, 1.0);
    enableRawMode();
    signal(SIGINT, signalHandler);
    signal(SIGTERM, signalHandler);
    while (time <= 50.0) {
        char input;
        while (read(STDIN_FILENO, &input, 1) > 0) {
            if (input == 'w') throttle += 0.01;
            if (input == 's') throttle -= 0.01;
            if (input == 'q') {
                disableRawMode();
                std::cout << "\nExiting...\n";
                return 0;
            }
        }
        const auto& real = engine.getState();
        EngineState measured = real;
        measured.rpm += rpmNoise(rng);
        measured.egt += egtNoise(rng);
        measured.rpm = std::max(0.0, measured.rpm);
        throttle = std::clamp(throttle, 0.0, 1.0);
        const double fuel = fadec.update(throttle, measured, dt);
        engine.update(fuel, dt);
        const auto& [rpm, fuelFlow, egt] = engine.getState();
        if (step % 20 == 0) {
            auto bar = [](const double v, const double max, const int width) {
                int n = static_cast<int>((v / max) * width);
                n = std::clamp(n, 0, width);
                return std::string(n, '#') + std::string(width - n, '-');
            };
            //double shownFuel = std::max(0.0, fuelFlow);
            std::cout << "\r"
                      << "RPM [" << bar(rpm, 900.0, 20) << "] " << static_cast<int>(rpm)
                      << " | Fuel [" << bar(fuelFlow, 45.0, 20) << "] " << fuelFlow
                      << " | EGT [" << bar(egt, 900.0, 20) << "] " << egt
                      << " | Thr [" << bar(throttle, 1.0, 20) << "] " << throttle
                      << "   " << std::flush;
        }
        std::this_thread::sleep_for(std::chrono::duration<double>(dt));
        time += dt;
        ++step;
    }
    disableRawMode();
    std::cout << "\nNumber of iterations: " << time / dt - 1 << std::endl;
    return 0;
}