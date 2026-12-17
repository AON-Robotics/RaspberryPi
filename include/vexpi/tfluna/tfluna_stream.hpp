#pragma once

#include "vexpi/serial/packet_sender.hpp"
#include "vexpi/tfluna/tfluna.hpp"

#include <atomic>
#include <string>
#include <thread>

namespace vexpi
{

// Samples one TF-Luna and publishes its readings on the shared V5 User Port.
class TflunaStream
{
  public:
    TflunaStream(std::string id, std::string device, PacketSender &packets, bool debugPackets = false);
    ~TflunaStream();

    TflunaStream(const TflunaStream &) = delete;
    TflunaStream &operator=(const TflunaStream &) = delete;

  private:
    void run();

    Tfluna sensor_;
    PacketSender &packets_;
    const bool debugPackets_;
    std::atomic<bool> stopRequested_{false};
    std::thread worker_;
};

} // namespace vexpi
