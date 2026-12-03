#pragma once

#include "vexpi/protocol/command_packet.hpp"
#include "vexpi/serial/packet_sender.hpp"

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <string_view>

namespace vexpi
{

enum class CommandResult { ok, invalidArguments, unsupported };

class CommandDispatcher
{
  public:
    using Handler = std::function<CommandResult(const packet::CommandRequest &)>;

    CommandDispatcher();

    // Register during setup. Handlers run on the polling thread and must return promptly.
    bool registerHandler(std::string name, Handler handler);
    CommandResult dispatch(const packet::CommandRequest &request) const;

  private:
    std::map<std::string, Handler, std::less<>> handlers_;
};

// Owns the command stream state. Call poll() from one thread.
class CommandPoller
{
  public:
    static constexpr auto kPollInterval = std::chrono::milliseconds(5);

    explicit CommandPoller(PacketSender &packets, CommandDispatcher dispatcher = {});

    // Process at most one read and return the ACK bytes successfully sent.
    std::string poll();

  private:
    void collectReplies(std::string_view bytes);

    PacketSender &packets_;
    const CommandDispatcher dispatcher_;
    std::uint64_t connection_ = 0;
    std::string line_;
    bool discardingLine_ = false;
    std::string replies_;
    std::chrono::steady_clock::time_point replyDeadline_{};
};

} // namespace vexpi
