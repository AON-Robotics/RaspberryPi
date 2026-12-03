#pragma once

#include "vexpi/commands/command_dispatcher.hpp"
#include "vexpi/serial/packet_sender.hpp"

#include <chrono>
#include <cstdint>
#include <string>
#include <string_view>

namespace vexpi
{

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
