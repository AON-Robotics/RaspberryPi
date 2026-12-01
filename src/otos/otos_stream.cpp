#include "vexpi/otos/otos_stream.hpp"
#include "vexpi/units.hpp"
#include "vexpi/protocol/vex_packet.hpp"

#include <chrono>
#include <cstdio>
#include <exception>
#include <thread>
#include <utility>

namespace vexpi
{
namespace
{
using Health = Otos::Health;
constexpr auto kSamplePeriod = std::chrono::milliseconds(20);
constexpr int kMaxConsecutiveFailures = 50;

const char *healthMessage(Health health)
{
    switch (health)
    {
    case Health::Unknown: return "health unknown";
    case Health::Healthy: return "readings recovered";
    case Health::Warning: return "tilt or optical tracking warning";
    case Health::Fatal: return "fatal optical tracking or IMU error";
    case Health::I2cFailure: return "I2C read failed";
    case Health::InvalidMeasurement: return "measurement invalid";
    }
    return "health unknown";
}
} // namespace

OtosStream::OtosStream(const std::string &bus, PacketSender &packets, OtosConfig config)
    : sensor_(bus), packets_(packets), config_(std::move(config)) {}

OtosStream::~OtosStream() { stop(); }

bool OtosStream::initialize()
{
    if (worker_.joinable())
        return false;
    initialized_ = false;

    if (!sensor_.connected())
    {
        std::fprintf(stderr, "OTOS not found\n");
        return false;
    }
    if (!sensor_.selfTest())
    {
        std::fprintf(stderr, "OTOS self-test failed\n");
        return false;
    }
    initialized_ = true;
    return true;
}

bool OtosStream::configure()
{
    if (worker_.joinable())
        return false;

    Otos::Pose offset;
    offset.x = units::inchesToMeters(config_.offsetXInches);
    offset.y = units::inchesToMeters(config_.offsetYInches);
    offset.h = units::degreesToRadians(config_.offsetDegrees);
    configured_ = sensor_.setOffset(offset) && sensor_.setLinearScalar(config_.linearScalar) &&
                  sensor_.setAngularScalar(config_.angularScalar);
    if (!configured_)
        std::fprintf(stderr, "OTOS configuration failed\n");
    return configured_;
}

bool OtosStream::calibrateImu()
{
    if (worker_.joinable())
        return false;

    trackingReset_ = false;
    std::fprintf(stderr, "Keep robot still: calibrating OTOS IMU\n");
    calibrated_ = sensor_.calibrateImu();
    if (!calibrated_)
        std::fprintf(stderr, "OTOS IMU calibration failed\n");
    return calibrated_;
}

bool OtosStream::resetTracking()
{
    if (worker_.joinable())
        return false;

    trackingReset_ = sensor_.resetTracking();
    if (!trackingReset_)
        std::fprintf(stderr, "OTOS tracking reset failed\n");
    return trackingReset_;
}

bool OtosStream::calibrate()
{
    return initialize() && configure() && calibrateImu() && resetTracking();
}

bool OtosStream::start()
{
    if (!initialized_ || !configured_ || !calibrated_ || !trackingReset_ || worker_.joinable())
        return false;

    failed_ = false;
    health_ = Health::Unknown;
    running_ = true;
    worker_ = std::thread([this]
    {
        try
        {
            run();
        }
        catch (const std::exception &e)
        {
            std::fprintf(stderr, "OTOS worker error: %s\n", e.what());
            failed_ = true;
        }
        catch (...)
        {
            std::fprintf(stderr, "OTOS worker error: unknown exception\n");
            failed_ = true;
        }
        running_ = false;
    });
    return true;
}

void OtosStream::stop()
{
    running_ = false;
    if (worker_.joinable())
        worker_.join();
}

void OtosStream::run()
{
    auto nextTick = std::chrono::steady_clock::now();
    int consecutiveFailures = 0;
    while (running_.load())
    {
        std::string packet;
        const Health health = readPositionPacket(packet);
        const Health previous = health_.exchange(health);
        if (health != previous && !(previous == Health::Unknown && health == Health::Healthy))
            std::fprintf(stderr, "OTOS %s\n", healthMessage(health));

        // Tilt and optical warnings can clear on their own. Suppress packets
        // while they are active and only latch persistent sensor/read errors.
        if (health == Health::Healthy || health == Health::Warning)
            consecutiveFailures = 0;
        else if (++consecutiveFailures >= kMaxConsecutiveFailures)
        {
            std::fprintf(stderr, "OTOS persistent failure: %s\n", healthMessage(health));
            failed_ = true;
            return;
        }

        if (health == Health::Healthy)
        {
            const bool sent = packets_.send(packet);
            if (config_.debugPackets)
            {
                std::fputs(sent ? "SENT " : "UNSENT ", stdout);
                std::fputs(packet.c_str(), stdout);
                std::fflush(stdout);
            }
        }

        nextTick += kSamplePeriod;
        const auto now = std::chrono::steady_clock::now();
        if (nextTick < now)
            nextTick = now;
        std::this_thread::sleep_until(nextTick);
    }
}

Otos::Health OtosStream::readPositionPacket(std::string &packet)
{
    Otos::Pose pose;
    const Health health = sensor_.samplePosition(pose);
    if (health != Health::Healthy)
        return health;
    packet = packet::otosPose(pose);
    return packet.empty() ? Health::InvalidMeasurement : Health::Healthy;
}

} // namespace vexpi
