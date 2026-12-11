#pragma once

#include "vexpi/otos/otos_stream.hpp"

#include <array>

namespace vexpi::robot
{

// Edit these values after measuring the installed OTOS on your robot.
inline OtosConfig otosConfig()
{
    OtosConfig config;
    config.offsetXInches = 0.0f;
    config.offsetYInches = 0.0f;
    config.offsetDegrees = 0.0f;
    config.linearScalar = 1.0f;
    config.angularScalar = 1.0f;
    return config;
}

struct TflunaDevice
{
    const char *id;
    const char *device;
};

// Add another entry only after verifying its separate UART on the robot.
inline constexpr std::array kTflunaDevices{
    TflunaDevice{"tfluna-1", "/dev/ttyAMA0"},
};

} // namespace vexpi::robot
