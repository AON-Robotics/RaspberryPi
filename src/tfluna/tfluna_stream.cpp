#include "vexpi/tfluna/tfluna_stream.hpp"

#include "vexpi/protocol/vex_packet.hpp"

#include <chrono>
#include <cstdio>
#include <exception>
#include <optional>
#include <utility>

namespace vexpi
{
namespace
{
constexpr auto kSendPeriod = std::chrono::milliseconds(50);
}

TflunaStream::TflunaStream(std::string id, std::string device, PacketSender &packets, bool debugPackets)
    : sensor_(std::move(id), std::move(device)), packets_(packets), debugPackets_(debugPackets)
{
    sensor_.start();
    worker_ = std::thread([this]
    {
        try
        {
            run();
        }
        catch (const std::exception &e)
        {
            std::fprintf(stderr, "TF-Luna %s stream error: %s\n", sensor_.id().c_str(), e.what());
        }
    });
}

TflunaStream::~TflunaStream()
{
    stopRequested_ = true;
    worker_.join();
}

void TflunaStream::run()
{
    std::optional<Tfluna::Clock::time_point> lastSentSample;
    while (!stopRequested_)
    {
        const auto tick = Tfluna::Clock::now();
        const auto reading = sensor_.reading();
        const bool valid = reading.status == Tfluna::Status::valid;
        // Publish valid samples at most once so the receiver cannot mistake a
        // repeated reading for new input while the sensor is stalling.
        if (!valid || reading.receivedAt != lastSentSample)
        {
            const auto packet = packet::tflunaDistance(sensor_.id(), reading);
            if (!packet.empty())
            {
                const bool sent = packets_.trySend(packet) == PacketSender::WriteResult::sent;
                if (sent && valid)
                    lastSentSample = reading.receivedAt;
                if (debugPackets_)
                    std::printf("%s %s", sent ? "SENT" : "UNSENT", packet.c_str());
            }
        }
        std::this_thread::sleep_until(tick + kSendPeriod);
    }
}

} // namespace vexpi
