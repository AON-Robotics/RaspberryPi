#include "vexpi/serial/packet_sender.hpp"
#include "vexpi/protocol/vex_packet.hpp"

#include <chrono>
#include <cstdio>
#include <utility>

namespace vexpi
{

PacketSender::PacketSender(std::string device) : device_(std::move(device)) {}

bool PacketSender::connectIfNeeded()
{
    if (link_.isOpen())
        return true;

    const auto now = std::chrono::steady_clock::now();
    if (now < nextOpen_)
        return false;
    if (!link_.open(device_))
    {
        disconnect();
        return false;
    }
    std::fprintf(stderr, "V5 User Port connected on %s\n", device_.c_str());
    return true;
}

bool PacketSender::send(const std::string &packet)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!connectIfNeeded())
        return false;
    if (link_.write(packet))
        return true;

    disconnect();
    return false;
}

void PacketSender::pollCommands()
{
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock || !connectIfNeeded())
        return;

    constexpr std::size_t maxLineLength = 64;
    char bytes[256];
    const auto count = link_.read(bytes, sizeof(bytes));
    if (count < 0)
    {
        disconnect();
        return;
    }

    std::string replies;
    for (ssize_t i = 0; i < count; ++i)
    {
        const char byte = bytes[i];
        if (byte == '\n')
        {
            if (!discardingLine_)
                replies += packet::commandReply(commandLine_);
            commandLine_.clear();
            discardingLine_ = false;
        }
        else if (!discardingLine_)
        {
            if (commandLine_.size() == maxLineLength)
            {
                commandLine_.clear();
                discardingLine_ = true;
            }
            else
                commandLine_ += byte;
        }
    }

    // Limit the time an ACK batch can hold up sensor writes on a stalled port.
    if (!replies.empty() && !link_.write(replies, std::chrono::milliseconds(2)))
        disconnect();
}

void PacketSender::disconnect()
{
    std::fprintf(stderr, "%s\n", link_.lastError().c_str());
    link_.close();
    commandLine_.clear();
    discardingLine_ = false;
    nextOpen_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
}

} // namespace vexpi
