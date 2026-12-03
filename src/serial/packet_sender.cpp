#include "vexpi/serial/packet_sender.hpp"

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
    ++connection_;
    std::fprintf(stderr, "V5 User Port connected on %s\n", device_.c_str());
    return true;
}

bool PacketSender::send(std::string_view packet)
{
    std::lock_guard<std::mutex> lock(mutex_);
    return connectIfNeeded() && write(packet, SerialLink::kWriteTimeout);
}

bool PacketSender::write(std::string_view packet, std::chrono::milliseconds timeout)
{
    if (link_.write(packet, timeout))
        return true;

    disconnect();
    return false;
}

std::optional<PacketSender::ReceivedBytes> PacketSender::tryRead(char *buffer, std::size_t capacity)
{
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock || !connectIfNeeded())
        return std::nullopt;

    const auto count = link_.read(buffer, capacity);
    if (count > 0)
        return ReceivedBytes{static_cast<std::size_t>(count), connection_};
    if (count < 0)
        disconnect();
    return std::nullopt;
}

PacketSender::WriteResult PacketSender::trySend(std::string_view packet, std::uint64_t connection)
{
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock)
        return WriteResult::busy;
    if (!link_.isOpen() || connection != connection_)
        return WriteResult::dropped;

    // Limit the time a reply can hold up sensor writes on a stalled port.
    return write(packet, std::chrono::milliseconds(2)) ? WriteResult::sent : WriteResult::dropped;
}

void PacketSender::disconnect()
{
    std::fprintf(stderr, "%s\n", link_.lastError().c_str());
    link_.close();
    nextOpen_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
}

} // namespace vexpi
