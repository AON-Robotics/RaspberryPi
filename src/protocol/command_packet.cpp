#include "vexpi/protocol/command_packet.hpp"

#include <algorithm>
#include <charconv>
#include <cstdint>

namespace vexpi::packet
{

bool isCommandName(std::string_view name)
{
    return !name.empty() && name.front() >= 'A' && name.front() <= 'Z' &&
           name.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") == std::string_view::npos;
}

std::optional<CommandRequest> parseCommand(std::string_view line)
{
    if (line.size() > kMaxCommandLineLength || line.substr(0, 2) != "C," ||
        !std::all_of(line.begin(), line.end(), [](char byte) { return byte >= ' ' && byte <= '~'; }))
        return std::nullopt;

    line.remove_prefix(2);
    const auto nameEnd = line.find(',');
    const auto name = line.substr(0, nameEnd);
    if (nameEnd == std::string_view::npos || !isCommandName(name))
        return std::nullopt;

    line.remove_prefix(nameEnd + 1);
    const auto idEnd = line.find(',');
    const auto id = line.substr(0, idEnd);
    std::uint32_t value = 0;
    const auto end = id.data() + id.size();
    const auto result = std::from_chars(id.data(), end, value);
    if (result.ec != std::errc{} || result.ptr != end)
        return std::nullopt;

    CommandRequest request{name, id, std::nullopt};
    if (idEnd != std::string_view::npos)
        request.arguments = line.substr(idEnd + 1);
    return request;
}

std::string commandAck(const CommandRequest &request)
{
    std::string ack = "A,";
    ack += request.requestId;
    ack += ",OK\n";
    return ack;
}

} // namespace vexpi::packet
