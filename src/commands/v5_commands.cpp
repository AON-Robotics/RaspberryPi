#include "vexpi/commands/v5_commands.hpp"
#include "vexpi/otos/otos_stream.hpp"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <utility>

namespace vexpi
{

CommandPoller::CommandPoller(PacketSender &packets, CommandDispatcher dispatcher)
    : packets_(packets), dispatcher_(std::move(dispatcher)) {}

std::string CommandPoller::poll()
{
    using Clock = std::chrono::steady_clock;
    if (!replies_.empty() && Clock::now() >= replyDeadline_)
        replies_.clear();

    if (replies_.empty())
    {
        char bytes[256];
        const auto received = packets_.tryRead(bytes, sizeof(bytes));
        if (!received)
            return {};

        if (connection_ != received->connection)
        {
            connection_ = received->connection;
            line_.clear();
            discardingLine_ = false;
        }
        collectReplies(std::string_view(bytes, received->size));
        replyDeadline_ = Clock::now() + std::chrono::milliseconds(20);
    }

    if (replies_.empty())
        return {};

    // Retain one batch if a sensor write owns the port. Never carry it to a new connection.
    switch (packets_.trySend(replies_, connection_))
    {
    case PacketSender::WriteResult::sent:
        return std::exchange(replies_, {});
    case PacketSender::WriteResult::dropped:
        replies_.clear();
        break;
    case PacketSender::WriteResult::busy:
        break;
    }
    return {};
}

void CommandPoller::collectReplies(std::string_view bytes)
{
    for (const char byte : bytes)
    {
        if (byte == '\n')
        {
            const auto request = discardingLine_ ? std::nullopt : packet::parseCommand(line_);
            if (request)
                replies_ += dispatcher_.dispatch(*request, connection_);
            line_.clear();
            discardingLine_ = false;
        }
        else if (!discardingLine_)
        {
            if (line_.size() == packet::kMaxCommandLineLength)
                discardingLine_ = true;
            else
                line_ += byte;
        }
    }
}

namespace
{

CommandResult ping(const packet::CommandRequest &request)
{
    return request.arguments ? CommandResult::invalidArguments : CommandResult::ok;
}

std::optional<Otos::Pose> parsePose(std::string_view arguments)
{
    double values[3];
    for (std::size_t i = 0; i < 3; ++i)
    {
        const auto comma = arguments.find(',');
        if ((comma == std::string_view::npos) != (i == 2))
            return std::nullopt;
        const auto field = arguments.substr(0, comma);
        if (field.empty())
            return std::nullopt;
        const auto end = field.data() + field.size();
        const auto result = std::from_chars(field.data(), end, values[i], std::chars_format::general);
        if (result.ec != std::errc{} || result.ptr != end || !std::isfinite(values[i]))
            return std::nullopt;
        if (comma != std::string_view::npos)
            arguments.remove_prefix(comma + 1);
    }

    const auto [forward, right, clockwise] = values;
    constexpr double kMaxInches = 393.7; // 10 m in the wire's units.
    if (forward < -kMaxInches || forward >= kMaxInches || right < -kMaxInches ||
        right >= kMaxInches || clockwise < -180.0 || clockwise > 180.0)
        return std::nullopt;

    // Undo the axis swap and heading inversion in packet::otosPose. Keep
    // floating-point rounding at the endpoints within the register range.
    const float maxMeters = std::nextafter(10.0f, 0.0f);
    const float maxRadians = std::nextafter(units::kPi, 0.0f);
    const float ccw = clockwise == -180.0 ? -180.0f : -static_cast<float>(clockwise);
    return Otos::Pose{std::clamp(units::inchesToMeters(static_cast<float>(right)), -10.0f, maxMeters),
                      std::clamp(units::inchesToMeters(static_cast<float>(forward)), -10.0f, maxMeters),
                      std::clamp(units::degreesToRadians(ccw), -units::kPi, maxRadians)};
}

const char *statusField(Otos::Health value)
{
    switch (value)
    {
    case Otos::Health::Unknown: return "UNKNOWN";
    case Otos::Health::Healthy: return "HEALTHY";
    case Otos::Health::Warning: return "WARNING";
    case Otos::Health::Fatal: return "FATAL";
    case Otos::Health::I2cFailure: return "I2C_FAILURE";
    case Otos::Health::TrackingReferenceLost: return "REFERENCE_LOST";
    case Otos::Health::InvalidMeasurement: return "INVALID_MEASUREMENT";
    }
    return "UNKNOWN";
}

const char *statusField(OtosStream::Calibration value)
{
    switch (value)
    {
    case OtosStream::Calibration::notStarted: return "NOT_STARTED";
    case OtosStream::Calibration::inProgress: return "IN_PROGRESS";
    case OtosStream::Calibration::complete: return "COMPLETE";
    case OtosStream::Calibration::failed: return "FAILED";
    }
    return "NOT_STARTED";
}

const char *statusField(OtosStream::Streaming value)
{
    switch (value)
    {
    case OtosStream::Streaming::stopped: return "STOPPED";
    case OtosStream::Streaming::waiting: return "WAITING";
    case OtosStream::Streaming::active: return "ACTIVE";
    case OtosStream::Streaming::paused: return "PAUSED";
    case OtosStream::Streaming::halted: return "HALTED";
    }
    return "STOPPED";
}

std::string statusReply(std::string_view id, const OtosStream::Status &status)
{
    std::string fields = "OTOS,";
    fields += status.available ? "1," : "0,";
    fields += statusField(status.health);
    fields += status.initialized ? ",1," : ",0,";
    fields += statusField(status.calibration);
    fields += ',';
    fields += statusField(status.streaming);
    fields += status.setPoseSupported ? ",1" : ",0";
    return packet::commandAck(id, fields);
}

std::string queueMutation(const std::shared_ptr<OtosStream> &otos,
                          const packet::CommandRequest &request, std::uint64_t connection,
                          std::optional<Otos::Pose> pose = std::nullopt)
{
    using Error = packet::CommandError;
    const auto error = otos ? otos->queueMutation(request, connection, pose) : Error::unavailable;
    return error ? packet::commandError(request.requestId, *error) : std::string{};
}

} // namespace

CommandDispatcher::CommandDispatcher() { registerHandler("PING", ping); }

bool CommandDispatcher::registerHandler(std::string name, Handler handler)
{
    return handler && registerHandler(std::move(name), [handler = std::move(handler)](
        const packet::CommandRequest &request, std::uint64_t)
    {
        return handler(request) == CommandResult::ok ? packet::commandAck(request.requestId) : std::string{};
    });
}

bool CommandDispatcher::registerHandler(std::string name, ReplyHandler handler)
{
    return packet::isCommandName(name) && handler &&
           handlers_.try_emplace(std::move(name), std::move(handler)).second;
}

std::string CommandDispatcher::dispatch(const packet::CommandRequest &request, std::uint64_t connection) const
{
    const auto handler = handlers_.find(request.name);
    if (handler == handlers_.end())
        return {};
    return handler->second(request, connection);
}

void registerOtosCommands(CommandDispatcher &dispatcher,
                          std::function<std::shared_ptr<OtosStream>()> getOtos)
{
    using Error = packet::CommandError;
    dispatcher.registerHandler("RESET_TRACKING", [getOtos](const auto &request, std::uint64_t connection)
    {
        if (request.arguments)
            return packet::commandError(request.requestId, Error::invalidArguments);
        return queueMutation(getOtos(), request, connection);
    });
    dispatcher.registerHandler("SET_POSE", [getOtos](const auto &request, std::uint64_t connection)
    {
        const auto pose = request.arguments ? parsePose(*request.arguments) : std::nullopt;
        if (!pose)
            return packet::commandError(request.requestId, Error::invalidArguments);
        return queueMutation(getOtos(), request, connection, pose);
    });
    dispatcher.registerHandler("GET_STATUS", [getOtos](const auto &request, std::uint64_t)
    {
        if (request.arguments)
            return packet::commandError(request.requestId, Error::invalidArguments);
        const auto otos = getOtos();
        return statusReply(request.requestId, otos ? otos->status() : OtosStream::Status{});
    });
}

} // namespace vexpi
