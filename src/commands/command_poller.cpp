#include "vexpi/commands/command_poller.hpp"

#include <utility>

namespace vexpi
{

CommandPoller::CommandPoller(PacketSender &packets, CommandDispatcher dispatcher)
    : packets_(packets), dispatcher_(std::move(dispatcher)) {}

std::string CommandPoller::poll()
{
    using Clock = std::chrono::steady_clock;
    if (!replies_.empty() && Clock::now() >= replyDeadline_)
        replies_.clear();

    if (replies_.empty())
    {
        char bytes[256];
        const auto received = packets_.tryRead(bytes, sizeof(bytes));
        if (!received)
            return {};

        if (connection_ != received->connection)
        {
            connection_ = received->connection;
            line_.clear();
            discardingLine_ = false;
        }
        collectReplies(std::string_view(bytes, received->size));
        replyDeadline_ = Clock::now() + std::chrono::milliseconds(20);
    }

    if (replies_.empty())
        return {};

    // Retain one batch if a sensor write owns the port. Never carry it to a new connection.
    switch (packets_.trySend(replies_, connection_))
    {
    case PacketSender::WriteResult::sent:
        return std::exchange(replies_, {});
    case PacketSender::WriteResult::dropped:
        replies_.clear();
        break;
    case PacketSender::WriteResult::busy:
        break;
    }
    return {};
}

void CommandPoller::collectReplies(std::string_view bytes)
{
    for (const char byte : bytes)
    {
        if (byte == '\n')
        {
            const auto request = discardingLine_ ? std::nullopt : packet::parseCommand(line_);
            if (request && dispatcher_.dispatch(*request) == CommandResult::ok)
                replies_ += packet::commandAck(*request);
            line_.clear();
            discardingLine_ = false;
        }
        else if (!discardingLine_)
        {
            if (line_.size() == packet::kMaxCommandLineLength)
                discardingLine_ = true;
            else
                line_ += byte;
        }
    }
}

} // namespace vexpi
