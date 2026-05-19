cmake_minimum_required(VERSION 3.16)
project(FADEC)

set(CMAKE_CXX_STANDARD 17)

include_directories(include)

add_executable(FADEC
        src/main.cpp
        src/core/EngineModel.cpp
        src/core/PIDController.cpp
        src/core/FuelActuator.cpp
        src/core/FADECController.cpp
)