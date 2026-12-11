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
    if (!connectIfNeeded())
        return false;
    if (write(packet, SerialLink::kWriteTimeout) == SerialLink::WriteStatus::complete)
        return true;

    disconnect();
    return false;
}

SerialLink::WriteStatus PacketSender::write(std::string_view packet, std::chrono::milliseconds timeout)
{
    std::string framed;
    if (needsNewline_)
    {
        // Close the truncated line as part of the next write, using its original budget.
        framed = '\n';
        framed += packet;
        packet = framed;
    }

    const auto result = link_.write(packet, timeout);
    if (result.status == SerialLink::WriteStatus::complete)
        needsNewline_ = false;
    else if (result.status == SerialLink::WriteStatus::partial)
        needsNewline_ = packet[result.bytesWritten - 1] != '\n';
    return result.status;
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

bool PacketSender::isConnectionOpen(std::uint64_t connection)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (!link_.isOpen() || connection != connection_)
        return false;
    if (link_.read(nullptr, 0) == 0)
        return true;
    disconnect();
    return false;
}

PacketSender::WriteResult PacketSender::trySend(std::string_view packet, std::optional<std::uint64_t> connection)
{
    std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
    if (!lock)
        return WriteResult::busy;
    const bool ready = connection ? link_.isOpen() && *connection == connection_ : connectIfNeeded();
    if (!ready)
        return WriteResult::dropped;

    // Bound the time a reply or telemetry write can hold the shared link.
    const auto status = write(packet, std::chrono::milliseconds(2));
    if (status == SerialLink::WriteStatus::complete)
        return WriteResult::sent;
    if (status == SerialLink::WriteStatus::ioError)
        disconnect();
    return WriteResult::dropped;
}

void PacketSender::disconnect()
{
    std::fprintf(stderr, "%s\n", link_.lastError().c_str());
    link_.close();
    needsNewline_ = false;
    nextOpen_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
}

} // namespace vexpi
