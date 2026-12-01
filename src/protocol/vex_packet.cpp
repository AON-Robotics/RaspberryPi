#include "vexpi/protocol/vex_packet.hpp"
#include "vexpi/units.hpp"

#include <charconv>
#include <cmath>
#include <cstdint>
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

std::string redTarget(int distanceInches)
{
    return "R," + std::to_string(distanceInches) + "\n";
}

std::string noTarget() { return "N,0\n"; }

std::string distanceOffset(int distance, int offset)
{
    return std::to_string(distance) + "," + std::to_string(offset) + "\n";
}

std::string commandReply(std::string_view line)
{
    if (line.substr(0, 2) != "C,")
        return {};
    const auto separator = line.find(',', 2);
    if (separator == std::string_view::npos)
        return {};

    const auto command = line.substr(2, separator - 2);
    const auto id = line.substr(separator + 1);
    std::uint32_t requestId = 0;
    const auto end = id.data() + id.size();
    const auto result = std::from_chars(id.data(), end, requestId);
    if (result.ec != std::errc{} || result.ptr != end)
        return {};

    if (command == "PING")
        return "A," + std::string(id) + ",OK\n";
    return {};
}

} // namespace vexpi::packet
