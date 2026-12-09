#pragma once

#include "vexpi/otos/otos.hpp"
#include "vexpi/protocol/command_packet.hpp"
#include "vexpi/serial/packet_sender.hpp"

#include <atomic>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

namespace vexpi
{

struct OtosConfig
{
    float offsetXInches = 0.0f;
    float offsetYInches = 0.0f;
    float offsetDegrees = 0.0f;
    float linearScalar = 1.0f;
    float angularScalar = 1.0f;
    bool debugPackets = false;
};

// Owns OTOS startup and its background packet stream. Other sensor
// workers can share the same PacketSender.
class OtosStream
{
  public:
    OtosStream(const std::string &bus, PacketSender &packets, OtosConfig config = {});
    ~OtosStream();

    OtosStream(const OtosStream &) = delete;
    OtosStream &operator=(const OtosStream &) = delete;

    // Setup operations are available while the worker is stopped and joined.
    bool initialize();
    bool configure();
    bool calibrateImu(); // Robot must be stationary.
    bool resetTracking();
    bool calibrate(); // Full startup sequence for existing callers.
    bool start();
    void stop();

    enum class Calibration { notStarted, inProgress, complete, failed };
    enum class Streaming { stopped, waiting, active, paused, halted };

    struct Status
    {
        bool available = false;
        Otos::Health health = Otos::Health::Unknown;
        bool initialized = false;
        Calibration calibration = Calibration::notStarted;
        Streaming streaming = Streaming::stopped;
        bool setPoseSupported = false;
    };

    Status status() const;
    bool failed() const { return status().streaming == Streaming::halted; }
    Otos::Health health() const { return status().health; }

    // A missing pose means RESET_TRACKING. On acceptance the worker owns the reply.
    std::optional<packet::CommandError> queueMutation(const packet::CommandRequest &request,
                                                      std::uint64_t connection,
                                                      std::optional<Otos::Pose> pose);

  private:
    struct Mutation
    {
        std::string id;
        std::uint64_t connection;
        std::optional<Otos::Pose> pose;
    };

    void run();
    Otos::Health readPositionPacket(std::string &packet);
    Otos::Health executeMutation(const Mutation &mutation, Otos::Health health);

    Otos sensor_;
    PacketSender &packets_;
    OtosConfig config_;
    std::thread worker_;
    std::atomic<bool> running_{false};
    mutable std::mutex stateMutex_;
    Status status_;
    std::optional<Mutation> mutation_;
    std::uint64_t mutationConnection_ = 0;
    std::optional<std::uint32_t> latestMutationId_;
    bool canVerifyContinuity_ = false;
    bool configured_ = false;
    bool trackingReset_ = false;
};

} // namespace vexpi
