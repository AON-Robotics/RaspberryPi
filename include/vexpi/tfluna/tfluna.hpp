#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <system_error>
#include <thread>

namespace vexpi
{

// Receives the TF-Luna's standard 9-byte centimeter frames on one Linux UART.
class Tfluna
{
  public:
    using Clock = std::chrono::steady_clock;
    static constexpr auto kStaleAfter = std::chrono::milliseconds(250);

    enum class Status { unavailable, waiting, valid, invalid, stale };

    struct Measurement
    {
        std::uint16_t distanceCm;
        std::uint16_t strength;
    };

    struct Reading
    {
        Status status = Status::unavailable;
        // For invalid frames these are the raw values, for diagnostics only.
        std::optional<Measurement> measurement;
        // Monotonic receive time. Retained when a reading goes stale.
        std::optional<Clock::time_point> receivedAt;
        std::error_code uartError;
    };

    Tfluna(std::string id, std::string device);
    ~Tfluna();

    Tfluna(const Tfluna &) = delete;
    Tfluna &operator=(const Tfluna &) = delete;

    const std::string &id() const { return id_; }
    const std::string &device() const { return device_; }

    // One owner controls the worker lifecycle. reading() is safe while it runs.
    void start();
    void stop();
    Reading reading() const;

  private:
    void run();
    int receive(int fd);
    void publish(Reading reading);

    const std::string id_;
    const std::string device_;
    std::atomic<bool> stopRequested_{false};
    std::thread worker_;
    mutable std::mutex mutex_;
    Reading latest_;
};

} // namespace vexpi
