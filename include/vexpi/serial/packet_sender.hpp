#pragma once

#include "vexpi/serial/serial_link.hpp"

#include <chrono>
#include <mutex>
#include <string>

namespace vexpi
{

// Shared V5 User Port for sensor writes and command reception.
// The same lock protects both directions and connection retries.
class PacketSender
{
  public:
    explicit PacketSender(std::string device);

    bool send(const std::string &packet);
    // Process at most one chunk of input. Call regularly from a command worker.
    void pollCommands();

  private:
    bool connectIfNeeded();
    void disconnect();

    const std::string device_;
    SerialLink link_;
    std::mutex mutex_;
    std::chrono::steady_clock::time_point nextOpen_{};
    std::string commandLine_;
    bool discardingLine_ = false;
};

} // namespace vexpi
