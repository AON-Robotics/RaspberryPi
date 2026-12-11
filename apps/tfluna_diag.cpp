#include "robot_config.hpp"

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

void printUsage(const char *program, FILE *out)
{
    const auto &sensor = vexpi::robot::kTflunaDevices.front();
    std::fprintf(out, "Usage: %s [--debug] [sensor-id uart-device]\n", program);
    std::fprintf(out, "  Defaults to %s on %s\n", sensor.id, sensor.device);
    std::fprintf(out, "  --debug  Include sample age and UART errors\n");
}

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

void printReading(const vexpi::Tfluna &sensor, bool debug)
{
    const auto reading = sensor.reading();
    std::printf("%s %s status=%s", sensor.id().c_str(), sensor.device().c_str(), statusName(reading.status));
    if (reading.measurement)
        std::printf(" distance_cm=%u strength=%u", static_cast<unsigned>(reading.measurement->distanceCm),
                    static_cast<unsigned>(reading.measurement->strength));
    if (debug && reading.receivedAt)
    {
        const auto age = std::chrono::duration_cast<std::chrono::milliseconds>(
            vexpi::Tfluna::Clock::now() - *reading.receivedAt);
        std::printf(" age_ms=%lld", static_cast<long long>(age.count()));
    }
    if (debug && reading.uartError)
        std::printf(" (%s)", reading.uartError.message().c_str());
    std::puts("");
}
} // namespace

int main(int argc, char **argv)
{
    auto config = vexpi::robot::kTflunaDevices.front();
    bool debug = false;
    int positionals = 0;
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--debug") == 0)
            debug = true;
        else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0)
        {
            printUsage(argv[0], stdout);
            return 0;
        }
        else if (argv[i][0] == '-' || argv[i][0] == '\0' || positionals == 2)
        {
            printUsage(argv[0], stderr);
            return 2;
        }
        else if (positionals++ == 0)
            config.id = argv[i];
        else
            config.device = argv[i];
    }
    if (positionals == 1)
    {
        printUsage(argv[0], stderr);
        return 2;
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    std::setvbuf(stdout, nullptr, _IOLBF, 0);

    try
    {
        vexpi::Tfluna sensor(config.id, config.device);
        sensor.start();
        while (!stopRequested)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            if (!stopRequested)
                printReading(sensor, debug);
        }
    }
    catch (const std::exception &e)
    {
        std::fprintf(stderr, "TF-Luna diagnostic failed: %s\n", e.what());
        return 1;
    }
}
