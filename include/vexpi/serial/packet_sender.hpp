#pragma once

#include "vexpi/serial/serial_link.hpp"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>

namespace vexpi
{

// Shared, reconnecting V5 User Port for sensor writes and incoming bytes.
// The same lock protects both directions and connection retries.
class PacketSender
{
  public:
    explicit PacketSender(std::string device);

    struct ReceivedBytes
    {
        std::size_t size;
        std::uint64_t connection;
    };

    enum class WriteResult { sent, busy, dropped };

    bool send(std::string_view packet);
    std::optional<ReceivedBytes> tryRead(char *buffer, std::size_t capacity);
    // Check for a serial hangup without consuming input or reopening the port.
    bool isConnectionOpen(std::uint64_t connection);
    // Bounded best-effort write. Pass the originating connection for replies.
    // A packet without a connection can use any current or newly opened link.
    WriteResult trySend(std::string_view packet, std::optional<std::uint64_t> connection = std::nullopt);

  private:
    bool connectIfNeeded();
    SerialLink::WriteStatus write(std::string_view packet, std::chrono::milliseconds timeout);
    void disconnect();

    const std::string device_;
    SerialLink link_;
    std::mutex mutex_;
    std::chrono::steady_clock::time_point nextOpen_{};
    std::uint64_t connection_ = 0;
    bool needsNewline_ = false;
};

} // namespace vexpi
