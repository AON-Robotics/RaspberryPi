#pragma once

#include "vexpi/protocol/command_packet.hpp"
#include "vexpi/serial/packet_sender.hpp"

#include <chrono>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <string_view>

namespace vexpi
{

class OtosStream;

enum class CommandResult { ok, invalidArguments, unsupported };

class CommandDispatcher
{
  public:
    using Handler = std::function<CommandResult(const packet::CommandRequest &)>;
    using ReplyHandler = std::function<std::string(const packet::CommandRequest &, std::uint64_t)>;

    CommandDispatcher();

    // Register during setup. Handlers run on the polling thread and must return promptly.
    bool registerHandler(std::string name, Handler handler);
    // An empty reply lets a handler defer completion or ignore a request.
    bool registerHandler(std::string name, ReplyHandler handler);
    std::string dispatch(const packet::CommandRequest &request, std::uint64_t connection) const;

  private:
    std::map<std::string, ReplyHandler, std::less<>> handlers_;
};

void registerOtosCommands(CommandDispatcher &dispatcher,
                          std::function<std::shared_ptr<OtosStream>()> getOtos);

// Owns the command stream state. Call poll() from one thread.
class CommandPoller
{
  public:
    static constexpr auto kPollInterval = std::chrono::milliseconds(5);

    explicit CommandPoller(PacketSender &packets, CommandDispatcher dispatcher = {});

    // Process at most one read and return the immediate reply bytes sent here.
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
