#include "vexpi/tfluna/tfluna.hpp"

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <exception>
#include <thread>

namespace
{
volatile std::sig_atomic_t stopRequested = 0;
void onSignal(int) { stopRequested = 1; }

const char *statusName(vexpi::Tfluna::Status status)
{
    using Status = vexpi::Tfluna::Status;
    switch (status)
    {
    case Status::unavailable: return "unavailable";
    case Status::waiting: return "waiting";
    case Status::valid: return "valid";
    case Status::invalid: return "invalid";
    case Status::stale: return "stale";
    }
    return "unknown";
}

void printReading(const vexpi::Tfluna &sensor)
{
    const auto reading = sensor.reading();
    std::printf("%s %s status=%s", sensor.id().c_str(), sensor.device().c_str(), statusName(reading.status));
    if (reading.measurement)
        std::printf(" distance_cm=%u strength=%u", static_cast<unsigned>(reading.measurement->distanceCm),
                    static_cast<unsigned>(reading.measurement->strength));
    if (reading.receivedAt)
    {
        const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
            vexpi::Tfluna::Clock::now() - *reading.receivedAt);
        std::printf(" age_ms=%lld", static_cast<long long>(age.count()));
    }
    if (reading.uartError)
        std::printf(" (%s)", reading.uartError.message().c_str());
    std::puts("");
}
} // namespace

int main(int argc, char **argv)
{
    const bool help = argc == 2 && (std::strcmp(argv[1], "--help") == 0 || std::strcmp(argv[1], "-h") == 0);
    if (argc != 3 || argv[1][0] == '\0' || argv[2][0] == '\0')
    {
        std::fprintf(help ? stdout : stderr, "Usage: %s <sensor-id> <uart-device>\n", argv[0]);
        return help ? 0 : 2;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::setvbuf(stdout, nullptr, _IOLBF, 0);

    try
    {
        vexpi::Tfluna sensor(argv[1], argv[2]);
        sensor.start();
        while (!stopRequested)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            if (!stopRequested)
                printReading(sensor);
        }
    }
    catch (const std::exception &e)
    {
        std::fprintf(stderr, "TF-Luna diagnostic failed: %s\n", e.what());
        return 1;
    }
}
