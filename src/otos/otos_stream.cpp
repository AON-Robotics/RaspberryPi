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
using Error = packet::CommandError;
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

bool terminal(Health health)
{
    return health == Health::Fatal || health == Health::TrackingReferenceLost ||
           health == Health::InvalidMeasurement;
}
} // namespace

OtosStream::OtosStream(const std::string &bus, PacketSender &packets, OtosConfig config)
    : sensor_(bus), packets_(packets), config_(std::move(config)) {}

OtosStream::~OtosStream() { stop(); }

bool OtosStream::initialize()
{
    if (worker_.joinable())
        return false;
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        status_.available = false;
        status_.health = Health::Unknown;
        status_.initialized = false;
        status_.setPoseSupported = false;
    }

    if (!sensor_.connected())
    {
        std::fprintf(stderr, "OTOS not found\n");
        return false;
    }
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        status_.available = true;
    }
    uint8_t hwMajor, hwMinor, fwMajor, fwMinor;
    if (!sensor_.version(hwMajor, hwMinor, fwMajor, fwMinor))
    {
        std::fprintf(stderr, "OTOS version read failed\n");
        std::lock_guard<std::mutex> lock(stateMutex_);
        status_.available = false;
        status_.health = Health::I2cFailure;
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
    std::lock_guard<std::mutex> lock(stateMutex_);
    status_.initialized = true;
    status_.setPoseSupported = fwMajor == 1 && fwMinor == 0;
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
    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        status_.calibration = Calibration::inProgress;
    }
    std::fprintf(stderr, "Keep robot still: calibrating OTOS IMU\n");
    const bool calibrated = sensor_.calibrateImu();
    if (!calibrated)
        std::fprintf(stderr, "OTOS IMU calibration failed\n");
    std::lock_guard<std::mutex> lock(stateMutex_);
    status_.calibration = calibrated ? Calibration::complete : Calibration::failed;
    if (calibrated)
        status_.streaming = Streaming::stopped;
    return calibrated;
}

bool OtosStream::resetTracking()
{
    if (worker_.joinable())
        return false;

    trackingReset_ = sensor_.resetTracking();
    if (!trackingReset_)
    {
        std::fprintf(stderr, "OTOS tracking reset failed\n");
        std::lock_guard<std::mutex> lock(stateMutex_);
        status_.available = false;
        status_.health = Health::I2cFailure;
    }
    return trackingReset_;
}

bool OtosStream::calibrate()
{
    return initialize() && configure() && calibrateImu() && resetTracking();
}

bool OtosStream::start()
{
    const auto snapshot = status();
    if (worker_.joinable() || snapshot.streaming == Streaming::halted || !snapshot.initialized ||
        !configured_ || snapshot.calibration != Calibration::complete || !trackingReset_)
        return false;

    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        status_.health = Health::Unknown;
        status_.streaming = Streaming::waiting;
    }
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
            std::lock_guard<std::mutex> lock(stateMutex_);
            status_.health = Health::Unknown;
            status_.streaming = Streaming::halted;
        }
        catch (...)
        {
            std::fprintf(stderr, "OTOS worker error: unknown exception\n");
            std::lock_guard<std::mutex> lock(stateMutex_);
            status_.health = Health::Unknown;
            status_.streaming = Streaming::halted;
        }
        running_ = false;
        std::lock_guard<std::mutex> lock(stateMutex_);
        mutation_.reset();
        if (status_.streaming != Streaming::halted)
            status_.streaming = Streaming::stopped;
    });
    return true;
}

void OtosStream::stop()
{
    running_ = false;
    if (worker_.joinable())
        worker_.join();
}

OtosStream::Status OtosStream::status() const
{
    std::lock_guard<std::mutex> lock(stateMutex_);
    Status snapshot = status_;
    if (mutation_ && snapshot.streaming == Streaming::active)
        snapshot.streaming = Streaming::paused;
    return snapshot;
}

std::optional<Error> OtosStream::queueMutation(const packet::CommandRequest &request,
                                              std::uint64_t connection,
                                              std::optional<Otos::Pose> pose)
{
    if (pose && !Otos::isPositionRepresentable(*pose))
        return Error::invalidArguments;

    std::lock_guard<std::mutex> lock(stateMutex_);
    if (connection == mutationConnection_ && latestMutationId_ && request.id <= *latestMutationId_)
        return Error::duplicateRequest;
    if (status_.streaming == Streaming::halted ||
        (status_.health != Health::Healthy && status_.health != Health::Unknown))
        return status_.health == Health::I2cFailure ? Error::unavailable : Error::unhealthy;
    if (!running_ || !status_.available || status_.health == Health::Unknown)
        return Error::unavailable;
    if (pose && !status_.setPoseSupported)
        return Error::unsupported;
    if (mutation_)
        return Error::busy;

    mutation_ = Mutation{std::string(request.requestId), connection, pose};
    mutationConnection_ = connection;
    latestMutationId_ = request.id;
    return std::nullopt;
}

void OtosStream::run()
{
    bool transportDegraded = false;
    while (running_.load())
    {
        auto tick = std::chrono::steady_clock::now();
        std::string packet;
        Health health = readPositionPacket(packet);
        if (health == Health::Healthy && transportDegraded && !canVerifyContinuity_)
            health = Health::TrackingReferenceLost;
        Health previous;
        std::optional<Mutation> mutation;
        {
            std::lock_guard<std::mutex> lock(stateMutex_);
            previous = status_.health;
            status_.health = health;
            status_.available = health != Health::I2cFailure;
            status_.streaming = health == Health::Healthy ? Streaming::active : Streaming::paused;
            mutation = mutation_;
        }

        if (mutation)
        {
            health = executeMutation(*mutation, health);
            packet.clear();
            tick = std::chrono::steady_clock::now();
        }

        if (terminal(health))
        {
            std::fprintf(stderr, "OTOS stream halted: %s\n", healthMessage(health));
            std::lock_guard<std::mutex> lock(stateMutex_);
            status_.streaming = Streaming::halted;
            return;
        }

        if (health == Health::I2cFailure)
        {
            if (!transportDegraded)
                std::fprintf(stderr, "OTOS stream degraded: I2C communication failed; retrying reads\n");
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
        }

        if (!packet.empty() && health == Health::Healthy)
        {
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

Otos::Health OtosStream::executeMutation(const Mutation &mutation, Health health)
{
    // A detected disconnect cancels work that has not reached the sensor.
    // Once an I2C transfer begins it can finish even if the serial peer leaves.
    const bool connected = running_ && packets_.isConnectionOpen(mutation.connection);
    std::optional<Error> error;
    if (connected)
    {
        if (health == Health::I2cFailure)
            error = Error::unavailable;
        else if (health != Health::Healthy)
            error = Error::unhealthy;
        else if (!(mutation.pose ? sensor_.setPosition(*mutation.pose) : sensor_.resetTracking()))
        {
            error = Error::hardwareFailure;
            health = Health::I2cFailure;
        }
    }

    {
        std::lock_guard<std::mutex> lock(stateMutex_);
        mutation_.reset();
        status_.health = health;
        status_.available = health != Health::I2cFailure;
        status_.streaming = Streaming::paused;
    }

    if (connected)
    {
        const auto reply = error ? packet::commandError(mutation.id, *error) :
                                   packet::commandAck(mutation.id);
        // Keep the next pose behind the completion, with the command poller's
        // bounded retry budget. A dropped reply is never sent on a later link.
        const auto deadline = std::chrono::steady_clock::now() + kSamplePeriod;
        while (std::chrono::steady_clock::now() < deadline &&
               packets_.trySend(reply, mutation.connection) == PacketSender::WriteResult::busy)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return health;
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
