#include "vexpi/tfluna/tfluna.hpp"

#include <array>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <numeric>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>
#include <utility>

namespace vexpi
{
namespace
{
constexpr auto kRetryDelay = std::chrono::milliseconds(250);
constexpr int kPollTimeoutMs = 50;
constexpr std::uint8_t kHeader = 0x59;

bool configureUart(int fd)
{
    termios tty{};
    if (::tcgetattr(fd, &tty) != 0)
        return false;

    ::cfmakeraw(&tty);
    tty.c_iflag = 0;
    tty.c_cflag &= ~(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS);
    tty.c_cflag |= CS8 | CLOCAL | CREAD;
    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 0;
    return ::cfsetispeed(&tty, B115200) == 0 && ::cfsetospeed(&tty, B115200) == 0 &&
           ::tcsetattr(fd, TCSANOW, &tty) == 0;
}

std::uint16_t decodeWord(const std::uint8_t *bytes)
{
    return static_cast<std::uint16_t>(bytes[0] | (bytes[1] << 8));
}

bool validMeasurement(const Tfluna::Measurement &measurement)
{
    // Benewake manual sections 6.4 and 6.9: usable range, weak signal and overexposure.
    return measurement.distanceCm >= 20 && measurement.distanceCm <= 800 &&
           measurement.strength >= 100 && measurement.strength <= 32768;
}

class FrameDecoder
{
  public:
    std::optional<Tfluna::Measurement> consume(std::uint8_t byte)
    {
        if (used_ < 2 && byte != kHeader)
        {
            used_ = 0;
            return std::nullopt;
        }
        frame_[used_++] = byte;
        if (used_ != frame_.size())
            return std::nullopt;

        const auto checksum = std::accumulate(frame_.begin(), frame_.end() - 1, 0u);
        if (static_cast<std::uint8_t>(checksum) == frame_.back())
        {
            used_ = 0;
            return Tfluna::Measurement{decodeWord(&frame_[2]), decodeWord(&frame_[4])};
        }

        // A bad candidate may already contain the next header. Keep the earliest
        // overlapping pair, or a trailing first header byte from the next frame.
        std::size_t next = 1;
        while (next + 1 < frame_.size() && (frame_[next] != kHeader || frame_[next + 1] != kHeader))
            ++next;
        used_ = frame_[next] == kHeader ? frame_.size() - next : 0;
        std::memmove(frame_.data(), frame_.data() + next, used_);
        return std::nullopt;
    }

  private:
    std::array<std::uint8_t, 9> frame_{};
    std::size_t used_ = 0;
};
} // namespace

Tfluna::Tfluna(std::string id, std::string device) : id_(std::move(id)), device_(std::move(device)) {}

Tfluna::~Tfluna() { stop(); }

void Tfluna::start()
{
    if (worker_.joinable())
        return;
    stopRequested_ = false;
    worker_ = std::thread(&Tfluna::run, this);
}

void Tfluna::stop()
{
    stopRequested_ = true;
    if (worker_.joinable())
        worker_.join();
    publish({});
}

Tfluna::Reading Tfluna::reading() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    auto snapshot = latest_;
    if (snapshot.receivedAt && Clock::now() - *snapshot.receivedAt >= kStaleAfter)
    {
        snapshot.status = Status::stale;
        snapshot.measurement.reset();
    }
    return snapshot;
}

void Tfluna::publish(Reading reading)
{
    std::lock_guard<std::mutex> lock(mutex_);
    latest_ = reading;
}

void Tfluna::run()
{
    while (!stopRequested_)
    {
        const int fd = ::open(device_.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        int error;
        if (fd < 0)
            error = errno;
        else
        {
            // The runtime and diagnostic both honor this lock on the UART.
            if (::flock(fd, LOCK_EX | LOCK_NB) == 0 && configureUart(fd))
                error = receive(fd);
            else
                error = errno;
            ::close(fd);
        }
        if (stopRequested_)
            break;

        publish({Status::unavailable, {}, {}, {error, std::generic_category()}});
        std::this_thread::sleep_for(kRetryDelay);
    }
}

int Tfluna::receive(int fd)
{
    FrameDecoder decoder;
    publish({Status::waiting, {}, {}, {}});
    while (!stopRequested_)
    {
        pollfd pending{fd, POLLIN, 0};
        const int ready = ::poll(&pending, 1, kPollTimeoutMs);
        if (ready < 0 && errno != EINTR)
            return errno;
        if (ready <= 0)
            continue;
        if (pending.revents & (POLLERR | POLLHUP | POLLNVAL))
            return EIO;
        if (!(pending.revents & POLLIN))
            continue;

        std::uint8_t bytes[256];
        const auto count = ::read(fd, bytes, sizeof(bytes));
        if (count < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
            continue;
        if (count <= 0)
            return count < 0 ? errno : EIO;

        const auto receivedAt = Clock::now();
        std::optional<Measurement> latest;
        for (ssize_t i = 0; i < count; ++i)
        {
            if (auto measurement = decoder.consume(bytes[i]))
                latest = measurement;
        }
        if (latest)
            publish({validMeasurement(*latest) ? Status::valid : Status::invalid, latest, receivedAt, {}});
    }
    return 0;
}

} // namespace vexpi
