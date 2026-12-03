#pragma once

#include <cstddef>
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
    std::optional<std::string_view> arguments;
};

bool isCommandName(std::string_view name);

// Parse a complete line without its LF. The returned fields borrow the line.
std::optional<CommandRequest> parseCommand(std::string_view line);
std::string commandAck(const CommandRequest &request);

} // namespace vexpi::packet
