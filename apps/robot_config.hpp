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

// vexpi starts every entry by default. Verify each sensor's separate UART before adding it.
// For a robot without TF-Lunas, declare kTflunaDevices as an empty std::array<TflunaDevice, 0>.
inline constexpr std::array kTflunaDevices{
    TflunaDevice{"tfluna-1", "/dev/ttyAMA0"},
    TflunaDevice{"tfluna-2", "/dev/ttyAMA3"},
};

} // namespace vexpi::robot
