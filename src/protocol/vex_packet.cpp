#include "vexpi/protocol/vex_packet.hpp"
#include "vexpi/units.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace vexpi::packet
{

std::string otosPose(const Otos::Pose &pose)
{
    // OTOS: X right, Y forward, heading CCW. Override: X forward,
    // Y right, heading CW.
    const double x = units::metersToInches(pose.y);
    const double y = units::metersToInches(pose.x);
    const double heading = -units::radiansToDegrees(pose.h);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(heading))
        return {};

    char packet[96];
    const int size = std::snprintf(packet, sizeof(packet), "O,%.3f,%.3f,%.3f\n",
                                   x, y, heading);
    if (size <= 0 || size >= static_cast<int>(sizeof(packet)))
        return {};
    return std::string(packet, static_cast<size_t>(size));
}

std::string tflunaDistance(std::string_view id, const Tfluna::Reading &reading)
{
    if (id.empty() || id.size() > 32 || !std::all_of(id.begin(), id.end(), [](char c) {
            return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                   c == '-' || c == '_';
        }))
        return {};

    using Status = Tfluna::Status;
    const char *status;
    unsigned distance = 0;
    switch (reading.status)
    {
    case Status::valid:
        if (!reading.measurement)
            return {};
        distance = reading.measurement->distanceCm;
        status = "VALID";
        break;
    case Status::invalid: status = "INVALID"; break;
    case Status::stale: status = "STALE"; break;
    case Status::waiting: status = "WAITING"; break;
    case Status::unavailable: status = "UNAVAILABLE"; break;
    default: return {};
    }

    return "D," + std::string(id) + "," + std::to_string(distance) + "," + status + "\n";
}

std::string redTarget(int distanceInches)
{
    return "R," + std::to_string(distanceInches) + "\n";
}

std::string noTarget() { return "N,0\n"; }

std::string distanceOffset(int distance, int offset)
{
    return std::to_string(distance) + "," + std::to_string(offset) + "\n";
}

} // namespace vexpi::packet
