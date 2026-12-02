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
constexpr auto kTransportRetryPeriod = std::chrono::milliseconds(100);

const char *healthMessage(Health health)
{
    switch (health)
    {
    case Health::Unknown: return "health unknown";
    case Health::Healthy: return "readings recovered";
    case Health::Warning: return "tilt or optical tracking warning";
    case Health::Fatal: return "fatal optical tracking or IMU error";
    case Health::I2cFailure: return "I2C read failed";
    case Health::TrackingReferenceLost: return "tracking reference could not be verified";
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
    uint8_t hwMajor, hwMinor, fwMajor, fwMinor;
    if (!sensor_.version(hwMajor, hwMinor, fwMajor, fwMinor))
    {
        std::fprintf(stderr, "OTOS version read failed\n");
        return false;
    }
    // SparkFun firmware 1.0 clears the startup self-test result on boot. Only
    // use it as evidence of uninterrupted tracking on that verified firmware.
    canVerifyContinuity_ = fwMajor == 1 && fwMinor == 0;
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
    else
        failed_ = false;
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
    if (worker_.joinable() || failed_ || !initialized_ || !configured_ || !calibrated_ || !trackingReset_)
        return false;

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
    bool transportDegraded = false;
    while (running_.load())
    {
        const auto tick = std::chrono::steady_clock::now();
        std::string packet;
        Health health = readPositionPacket(packet);
        if (health == Health::Healthy && transportDegraded && !canVerifyContinuity_)
            health = Health::TrackingReferenceLost;
        const Health previous = health_.exchange(health);

        if (health == Health::Fatal || health == Health::TrackingReferenceLost ||
            health == Health::InvalidMeasurement)
        {
            std::fprintf(stderr, "OTOS stream halted: %s\n", healthMessage(health));
            failed_ = true;
            return;
        }

        if (health == Health::I2cFailure)
        {
            if (!transportDegraded)
                std::fprintf(stderr, "OTOS stream degraded: I2C read failed; retrying\n");
            transportDegraded = true;
        }
        else if (health == Health::Warning && previous != Health::Warning)
        {
            std::fprintf(stderr, "OTOS stream paused: %s\n", healthMessage(health));
        }

        if (health == Health::Healthy)
        {
            if (transportDegraded)
                std::fprintf(stderr, "OTOS I2C recovered; resuming with the existing tracking reference\n");
            else if (previous == Health::Warning)
                std::fprintf(stderr, "OTOS readings recovered; resuming pose stream\n");
            transportDegraded = false;
            const bool sent = packets_.send(packet);
            if (config_.debugPackets)
            {
                std::fputs(sent ? "SENT " : "UNSENT ", stdout);
                std::fputs(packet.c_str(), stdout);
                std::fflush(stdout);
            }
        }

        const auto period = health == Health::I2cFailure ? kTransportRetryPeriod : kSamplePeriod;
        std::this_thread::sleep_until(tick + period);
    }
}

Otos::Health OtosStream::readPositionPacket(std::string &packet)
{
    Otos::Pose pose;
    const Health health = sensor_.samplePosition(pose);
    if (health != Health::Healthy)
        return health;
    // Check after reading the pose so a reboot between status and pose cannot
    // turn a reset position into a packet from the previous tracking frame.
    const Health reference = sensor_.checkTrackingReference();
    if (reference != Health::Healthy)
        return reference;
    packet = packet::otosPose(pose);
    return packet.empty() ? Health::InvalidMeasurement : Health::Healthy;
}

} // namespace vexpi
