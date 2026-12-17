// Raspberry Pi entry point: configure and start sensor workers here.
// Usage: vexpi [--debug] [--tfluna ID]... [serial-device] [i2c-bus]

#include "robot_config.hpp"

#include "vexpi/commands/v5_commands.hpp"
#include "vexpi/otos/otos_stream.hpp"
#include "vexpi/serial/packet_sender.hpp"
#include "vexpi/serial/serial_link.hpp"
#include "vexpi/tfluna/tfluna_stream.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <exception>
#include <memory>
#include <thread>
#include <utility>

namespace
{
volatile std::sig_atomic_t stopRequested = 0;
void onSignal(int) { stopRequested = 1; }

void printUsage(const char *program, FILE *out)
{
    std::fprintf(out, "Usage: %s [--debug] [--tfluna ID]... [serial-device] [i2c-bus]\n", program);
    std::fprintf(out, "  --debug  Print sensor packets and whether the serial write succeeded\n");
    std::fprintf(out, "  --tfluna ID  Select a configured TF-Luna for manual testing (default: all configured)\n");
}
} // namespace

int main(int argc, char **argv)
{
    const char *port = vexpi::SerialLink::kDefaultDevice;
    const char *bus = vexpi::Otos::kDefaultBus;
    bool debugPackets = false;
    bool tflunaSubsetSelected = false;
    std::array<bool, vexpi::robot::kTflunaDevices.size()> tflunaEnabled{};
    int devices = 0;
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--debug") == 0)
            debugPackets = true;
        else if (std::strcmp(argv[i], "--tfluna") == 0 && i + 1 < argc)
        {
            const char *id = argv[++i];
            std::size_t sensor = 0;
            while (sensor < tflunaEnabled.size() &&
                   std::strcmp(id, vexpi::robot::kTflunaDevices[sensor].id) != 0)
                ++sensor;
            if (sensor == tflunaEnabled.size())
            {
                std::fprintf(stderr, "Unknown TF-Luna ID: %s\n", id);
                return 2;
            }
            tflunaEnabled[sensor] = true;
            tflunaSubsetSelected = true;
        }
        else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0)
        {
            printUsage(argv[0], stdout);
            return 0;
        }
        else if (argv[i][0] == '-' || devices >= 2)
        {
            printUsage(argv[0], stderr);
            return 2;
        }
        else if (devices++ == 0)
            port = argv[i];
        else
            bus = argv[i];
    }
    if (!tflunaSubsetSelected)
        tflunaEnabled.fill(true);

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    // Make redirected stdout useful immediately in the systemd journal.
    std::setvbuf(stdout, nullptr, _IOLBF, 0);
    std::fprintf(stderr, "Starting VEX coprocessor: serial=%s, I2C=%s\n", port, bus);
    vexpi::PacketSender packets(port);
    vexpi::OtosConfig otosConfig = vexpi::robot::otosConfig();
    otosConfig.debugPackets = debugPackets;

    // Keep handling V5 commands during OTOS startup and after an OTOS fault.
    std::shared_ptr<vexpi::OtosStream> otos;
    vexpi::CommandDispatcher dispatcher;
    vexpi::registerOtosCommands(dispatcher, [&otos] { return std::atomic_load(&otos); });
    vexpi::CommandPoller commands(packets, std::move(dispatcher));
    std::atomic<bool> commandsRunning{true};
    std::thread commandWorker([&]
    {
        while (commandsRunning.load())
        {
            commands.poll();
            std::this_thread::sleep_for(vexpi::CommandPoller::kPollInterval);
        }
    });

    std::array<std::unique_ptr<vexpi::TflunaStream>, tflunaEnabled.size()> tflunaWorkers;
    for (std::size_t i = 0; i < tflunaWorkers.size(); ++i)
    {
        if (!tflunaEnabled[i])
            continue;
        const auto &config = vexpi::robot::kTflunaDevices[i];
        try
        {
            tflunaWorkers[i] = std::make_unique<vexpi::TflunaStream>(config.id, config.device, packets, debugPackets);
            std::fprintf(stderr, "TF-Luna %s worker started for %s\n", config.id, config.device);
        }
        catch (const std::exception &e)
        {
            std::fprintf(stderr, "TF-Luna %s worker startup failed: %s\n", config.id, e.what());
        }
    }

    bool calibrationAttempted = false;
    bool streamStarted = false;
    while (!stopRequested && !calibrationAttempted)
    {
        std::shared_ptr<vexpi::OtosStream> candidate;
        try
        {
            // Reopen the bus on every attempt, including when it appeared late.
            candidate = std::make_shared<vexpi::OtosStream>(bus, packets, otosConfig);
            std::atomic_store(&otos, candidate);
            if (candidate->initialize() && candidate->configure() && !stopRequested)
            {
                calibrationAttempted = true;
                if (candidate->calibrateImu() && !stopRequested && candidate->resetTracking() &&
                    !stopRequested && candidate->start())
                {
                    streamStarted = true;
                    std::fprintf(stderr, "OTOS stream started\n");
                    while (!stopRequested && !candidate->failed())
                        std::this_thread::sleep_for(std::chrono::milliseconds(100));
                    candidate->stop();
                }
            }
        }
        catch (const std::exception &e)
        {
            std::fprintf(stderr, "OTOS startup/worker error: %s\n", e.what());
            if (!candidate)
                std::atomic_store(&otos, candidate);
        }
        if (!stopRequested && !calibrationAttempted)
        {
            std::fprintf(stderr, "Retrying OTOS initialization in 2 seconds\n");
            for (int i = 0; i < 20 && !stopRequested; ++i)
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    if (!stopRequested)
    {
        // The worker handles transport retries. A terminal fault needs a new,
        // deliberate startup, so keep systemd from automatically restarting us.
        const char *stage = streamStarted ? "stream halted" : "startup failed";
        std::fprintf(stderr, "OTOS %s; operator intervention required. Restart manually with the robot flat and still\n",
                     stage);
        while (!stopRequested)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    commandsRunning = false;
    commandWorker.join();
    for (auto &worker : tflunaWorkers)
        worker.reset();
    std::fprintf(stderr, "VEX coprocessor stopped\n");
    return 0;
}
