#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

namespace vexpi::packet
{

inline constexpr std::size_t kMaxCommandLineLength = 64;

struct CommandRequest
{
    std::string_view name;
    std::string_view requestId;
    std::uint32_t id;
    std::optional<std::string_view> arguments;
};

enum class CommandError
{
    invalidArguments,
    unavailable,
    unhealthy,
    unsupported,
    busy,
    duplicateRequest,
    hardwareFailure
};

bool isCommandName(std::string_view name);

// Parse a complete line without its LF. The returned fields borrow the line.
std::optional<CommandRequest> parseCommand(std::string_view line);
std::string commandAck(std::string_view id, std::string_view fields = {});
std::string commandError(std::string_view id, CommandError error);

} // namespace vexpi::packet
