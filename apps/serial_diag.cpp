#include "vexpi/serial/packet_sender.hpp"

#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstring>
#include <thread>

namespace
{
volatile std::sig_atomic_t stopRequested = 0;
void onSignal(int) { stopRequested = 1; }
} // namespace

int main(int argc, char **argv)
{
    const char *port = vexpi::SerialLink::kDefaultDevice;
    bool stream = false;
    bool portSpecified = false;
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--stream") == 0)
            stream = true;
        else if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0)
        {
            std::printf("Usage: %s [--stream] [serial-device]\n", argv[0]);
            std::puts("Reply to PING; --stream also sends synthetic poses at 50 Hz.");
            return 0;
        }
        else if (argv[i][0] == '-' || portSpecified)
        {
            std::fprintf(stderr, "Usage: %s [--stream] [serial-device]\n", argv[0]);
            return 2;
        }
        else
        {
            port = argv[i];
            portSpecified = true;
        }
    }

    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);
    vexpi::PacketSender packets(port);
    auto nextPose = std::chrono::steady_clock::now();
    while (!stopRequested)
    {
        packets.pollCommands();
        const auto now = std::chrono::steady_clock::now();
        if (stream && now >= nextPose)
        {
            packets.send("O,1.000,2.000,3.000\n");
            nextPose = now + std::chrono::milliseconds(20);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
}
