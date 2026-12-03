#include "vexpi/serial/serial_link.hpp"

#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

namespace vexpi
{

SerialLink::~SerialLink() { close(); }

bool SerialLink::open(const std::string &device)
{
    close();

    fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0)
    {
        lastError_ = "could not open " + device + ": " + std::strerror(errno);
        return false;
    }

    if (!configure())
    {
        lastError_ = "could not configure " + device + ": " + std::strerror(errno);
        close();
        return false;
    }

    lastError_.clear();
    return true;
}

void SerialLink::close()
{
    if (fd_ >= 0)
    {
        ::close(fd_);
        fd_ = -1;
    }
}

// Raw 115200 8N1: no parity, no flow control, no canonical mode, no output
// post-processing. Anything else would rewrite the bytes in transit.
bool SerialLink::configure()
{
    termios tty{};
    if (::tcgetattr(fd_, &tty) != 0)
        return false;

    if (::cfsetospeed(&tty, B115200) != 0 || ::cfsetispeed(&tty, B115200) != 0)
        return false;

    tty.c_iflag = 0;
    tty.c_lflag = 0;
    tty.c_oflag = 0;
    tty.c_cflag &= ~(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS);
    tty.c_cflag |= CS8 | CLOCAL | CREAD;
    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 0;

    return ::tcsetattr(fd_, TCSANOW, &tty) == 0;
}

ssize_t SerialLink::read(char *buffer, std::size_t capacity)
{
    if (fd_ < 0)
    {
        lastError_ = "serial port is closed";
        return -1;
    }

    pollfd pending{fd_, POLLIN, 0};
    const int ready = ::poll(&pending, 1, 0);
    if (ready < 0 && errno != EINTR)
    {
        lastError_ = std::string("serial poll failed: ") + std::strerror(errno);
        return -1;
    }
    if (ready <= 0)
        return 0;
    if (pending.revents & (POLLERR | POLLHUP | POLLNVAL))
    {
        lastError_ = "serial device disconnected";
        return -1;
    }
    if (!(pending.revents & POLLIN) || capacity == 0)
        return 0;

    const ssize_t count = ::read(fd_, buffer, capacity);
    if (count > 0)
        return count;
    if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
        return 0;
    lastError_ = count == 0 ? "serial device disconnected"
                            : std::string("serial read failed: ") + std::strerror(errno);
    return -1;
}

SerialLink::WriteResult SerialLink::write(std::string_view payload, std::chrono::milliseconds timeout)
{
    if (fd_ < 0)
    {
        lastError_ = "serial port is closed";
        return {WriteStatus::ioError, 0};
    }

    using Clock = std::chrono::steady_clock;
    const auto deadline = Clock::now() + timeout;
    std::size_t sent = 0;
    bool blocked = false;
    while (sent < payload.size())
    {
        const auto remaining = deadline - Clock::now();
        const bool expired = remaining <= Clock::duration::zero();
        if (blocked || expired)
        {
            // Check for a hangup even if the write budget has already expired.
            pollfd pending{fd_, POLLOUT, 0};
            const auto wait = expired ? std::chrono::milliseconds::zero()
                                      : std::chrono::ceil<std::chrono::milliseconds>(remaining);
            const int ready = ::poll(&pending, 1, static_cast<int>(wait.count()));
            if (ready < 0 && errno != EINTR)
            {
                lastError_ = std::string("serial poll failed: ") + std::strerror(errno);
                return {WriteStatus::ioError, sent};
            }
            if (ready > 0 && (pending.revents & (POLLERR | POLLHUP | POLLNVAL)))
            {
                lastError_ = "serial device disconnected";
                return {WriteStatus::ioError, sent};
            }
            if (ready == 0 || expired)
            {
                lastError_ = "serial write timed out";
                return {sent == 0 ? WriteStatus::timedOut : WriteStatus::partial, sent};
            }
            blocked = ready < 0 || !(pending.revents & POLLOUT);
            continue;
        }

        const ssize_t written = ::write(fd_, payload.data() + sent, payload.size() - sent);
        if (written > 0)
            sent += static_cast<std::size_t>(written);
        else if (written < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
            blocked = true;
        else if (written == 0 || errno != EINTR)
        {
            lastError_ = std::string("serial write failed: ") +
                         (written < 0 ? std::strerror(errno) : "zero-byte write");
            return {WriteStatus::ioError, sent};
        }
    }
    return {WriteStatus::complete, sent};
}

} // namespace vexpi
