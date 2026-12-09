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

    CommandRequest request{name, id, value, std::nullopt};
    if (idEnd != std::string_view::npos)
        request.arguments = line.substr(idEnd + 1);
    return request;
}

std::string commandAck(std::string_view id, std::string_view fields)
{
    std::string ack = "A,";
    ack += id;
    ack += ",OK";
    if (!fields.empty())
    {
        ack += ',';
        ack += fields;
    }
    ack += '\n';
    return ack;
}

std::string commandError(std::string_view id, CommandError error)
{
    const char *code = "";
    switch (error)
    {
    case CommandError::invalidArguments: code = "INVALID_ARGUMENTS"; break;
    case CommandError::unavailable: code = "OTOS_UNAVAILABLE"; break;
    case CommandError::unhealthy: code = "OTOS_UNHEALTHY"; break;
    case CommandError::unsupported: code = "UNSUPPORTED"; break;
    case CommandError::busy: code = "BUSY"; break;
    case CommandError::duplicateRequest: code = "DUPLICATE_REQUEST"; break;
    case CommandError::hardwareFailure: code = "HARDWARE_FAILURE"; break;
    }
    std::string reply = "A,";
    reply += id;
    reply += ",ERR,";
    reply += code;
    reply += '\n';
    return reply;
}

} // namespace vexpi::packet
