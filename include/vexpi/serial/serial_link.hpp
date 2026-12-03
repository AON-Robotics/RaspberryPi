#pragma once

#include <chrono>
#include <cstddef>
#include <string>
#include <string_view>
#include <sys/types.h>

namespace vexpi
{

// RAII wrapper around the USB serial link to the VEX V5 brain.
//
// A directly connected brain normally exposes two CDC-ACM devices. ttyACM0 is
// usually its communications/programming port and ttyACM1 its user/console
// port. User-program stdin is on the latter. Verify the interface name when
// other serial devices are present.
class SerialLink
{
  public:
    static constexpr const char *kDefaultDevice = "/dev/ttyACM1";
    static constexpr auto kWriteTimeout = std::chrono::milliseconds(100);

    SerialLink() = default;
    ~SerialLink();

    SerialLink(const SerialLink &) = delete;
    SerialLink &operator=(const SerialLink &) = delete;

    // Opens and configures the port. Returns false and sets lastError() on
    // failure; a failed open leaves the object closed but usable.
    bool open(const std::string &device = kDefaultDevice);
    void close();

    bool isOpen() const { return fd_ >= 0; }
    const std::string &lastError() const { return lastError_; }

    // Returns bytes read, zero when idle, or -1 on an error or disconnect.
    ssize_t read(char *buffer, std::size_t capacity);

    enum class WriteStatus { complete, timedOut, partial, ioError };

    struct WriteResult
    {
        WriteStatus status;
        std::size_t bytesWritten;
    };

    // A timeout with no progress is retryable. An I/O error can occur after progress.
    WriteResult write(std::string_view payload, std::chrono::milliseconds timeout = kWriteTimeout);

  private:
    bool configure();

    int fd_ = -1;
    std::string lastError_;
};

} // namespace vexpi
