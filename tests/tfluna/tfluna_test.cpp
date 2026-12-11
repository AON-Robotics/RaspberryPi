#include "vexpi/commands/v5_commands.hpp"
#include "vexpi/protocol/vex_packet.hpp"
#include "vexpi/tfluna/tfluna_stream.hpp"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <fcntl.h>
#include <stdexcept>
#include <string>
#include <termios.h>
#include <thread>
#include <unistd.h>

namespace
{
using namespace std::chrono_literals;
using Sensor = vexpi::Tfluna;
using Status = Sensor::Status;
using Frame = std::array<std::uint8_t, 9>;

void check(bool ok, const char *message)
{
    if (!ok)
        throw std::runtime_error(message);
}

class Pty
{
  public:
    Pty()
    {
        master_ = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        check(master_ >= 0 && ::grantpt(master_) == 0 && ::unlockpt(master_) == 0, "open PTY");
        const char *name = ::ptsname(master_);
        check(name != nullptr, "get PTY path");
        path = name;
    }

    ~Pty() { disconnect(); }

    void disconnect()
    {
        if (master_ >= 0)
            ::close(master_);
        master_ = -1;
    }

    void send(const std::uint8_t *data, std::size_t size) const
    {
        check(::write(master_, data, size) == static_cast<ssize_t>(size), "write PTY input");
    }

    template <std::size_t N>
    void send(const std::array<std::uint8_t, N> &data) const { send(data.data(), data.size()); }

    void verifyReceiveOnly() const
    {
        std::uint8_t byte;
        check(::read(master_, &byte, 1) == -1 && errno == EAGAIN, "TF-Luna sent or echoed UART bytes");
    }

    std::string receive() const
    {
        char bytes[512];
        const auto count = ::read(master_, bytes, sizeof(bytes));
        if (count > 0)
            return {bytes, static_cast<std::size_t>(count)};
        check(count == 0 || errno == EAGAIN || errno == EIO, "read PTY output");
        return {};
    }

    std::string path;

  private:
    int master_ = -1;
};

class ReplaceableDevice
{
  public:
    ReplaceableDevice() { check(::mkdtemp(dir_) != nullptr, "create temporary device directory"); }
    ~ReplaceableDevice()
    {
        ::unlink(path().c_str());
        ::rmdir(dir_);
    }

    std::string path() const { return std::string(dir_) + "/sensor"; }

    void pointAt(const Pty &pty) const
    {
        ::unlink(path().c_str());
        check(::symlink(pty.path.c_str(), path().c_str()) == 0, "attach simulated UART");
    }

  private:
    char dir_[sizeof("/tmp/vexpi-tfluna-XXXXXX")] = "/tmp/vexpi-tfluna-XXXXXX";
};

Frame makeFrame(std::uint16_t distance, std::uint16_t strength)
{
    Frame frame{0x59, 0x59, static_cast<std::uint8_t>(distance), static_cast<std::uint8_t>(distance >> 8),
                static_cast<std::uint8_t>(strength), static_cast<std::uint8_t>(strength >> 8), 0x04, 0x09, 0};
    for (std::size_t i = 0; i < frame.size() - 1; ++i)
        frame.back() += frame[i];
    return frame;
}

template <class Predicate>
Sensor::Reading awaitReading(const Sensor &sensor, Predicate matches, const char *message)
{
    const auto deadline = Sensor::Clock::now() + 1500ms;
    do
    {
        const auto reading = sensor.reading();
        if (matches(reading))
            return reading;
        std::this_thread::sleep_for(2ms);
    } while (Sensor::Clock::now() < deadline);
    throw std::runtime_error(message);
}

Sensor::Reading awaitStatus(const Sensor &sensor, Status status, const char *message)
{
    return awaitReading(sensor, [status](const auto &reading) { return reading.status == status; }, message);
}

Sensor::Reading awaitMeasurement(const Sensor &sensor, std::uint16_t distance, std::uint16_t strength,
                                 Status status = Status::valid)
{
    return awaitReading(sensor, [&](const auto &reading)
    {
        return reading.status == status && reading.receivedAt && reading.measurement &&
               reading.measurement->distanceCm == distance && reading.measurement->strength == strength;
    }, "expected decoded TF-Luna measurement");
}

void testFrames()
{
    Pty pty;
    Sensor sensor("first", pty.path);
    check(sensor.reading().status == Status::unavailable, "stopped sensor unavailable");
    sensor.start();
    awaitStatus(sensor, Status::waiting, "open UART waiting for a frame");

    const int slave = ::open(pty.path.c_str(), O_RDONLY | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    termios tty{};
    check(slave >= 0 && ::tcgetattr(slave, &tty) == 0, "inspect UART settings");
    ::close(slave);
    check(::cfgetispeed(&tty) == B115200 && ::cfgetospeed(&tty) == B115200 &&
          (tty.c_cflag & (CSIZE | PARENB | CSTOPB | CRTSCTS)) == CS8 &&
          (tty.c_iflag & (IXON | IXOFF | IXANY)) == 0 && (tty.c_lflag & (ECHO | ICANON)) == 0,
          "raw 115200 8N1 with flow control disabled");

    // Fixed frame including a checksum that wraps and multi-byte distance and strength.
    const Frame good{0x59, 0x59, 0x2c, 0x01, 0x70, 0x17, 0x04, 0x09, 0x73};
    pty.send(good.data(), 1);
    std::this_thread::sleep_for(15ms);
    check(sensor.reading().status == Status::waiting, "partial header does not publish");
    pty.send(good.data() + 1, 3);
    std::this_thread::sleep_for(15ms);
    check(sensor.reading().status == Status::waiting, "partial payload does not publish");
    pty.send(good.data() + 4, good.size() - 4);
    const auto first = awaitMeasurement(sensor, 300, 6000);
    check(*first.receivedAt <= Sensor::Clock::now(), "monotonic receive timestamp");
    pty.verifyReceiveOnly();

    auto bad = makeFrame(120, 650);
    bad.back() ^= 0x80;
    pty.send(bad);
    const auto stale = awaitStatus(sensor, Status::stale, "bad checksum must not refresh a good reading");
    check(!stale.measurement && stale.receivedAt == first.receivedAt, "stale snapshot suppresses distance and strength");

    // Noise and a broken frame whose payload overlaps the next header.
    const std::array<std::uint8_t, 17> overlap{0x00, 0x59, 0x05, 0xff, 0x59, 0x59, 1, 2,
                                              0x59, 0x59, 0x14, 0x00, 0x64, 0x00, 0x04, 0x09, 0x37};
    pty.send(overlap);
    awaitMeasurement(sensor, 20, 100);

    // Two complete frames in one write. The latest frame must be the second one.
    const auto upper = makeFrame(800, 32768);
    std::array<std::uint8_t, good.size() + upper.size()> burst;
    const auto next = std::copy(good.begin(), good.end(), burst.begin());
    std::copy(upper.begin(), upper.end(), next);
    pty.send(burst);
    awaitMeasurement(sensor, 800, 32768);

    // The first header byte can also appear where the bad checksum was expected.
    const std::array<std::uint8_t, 8> truncated{0x59, 0x59, 1, 2, 3, 4, 5, 6};
    pty.send(truncated);
    pty.send(makeFrame(21, 100));
    awaitMeasurement(sensor, 21, 100);

    const Sensor::Measurement invalid[]{{100, 99}, {100, 65535}, {100, 32769}, {0, 450}, {19, 450}, {801, 450}};
    for (const auto &measurement : invalid)
    {
        pty.send(makeFrame(measurement.distanceCm, measurement.strength));
        awaitMeasurement(sensor, measurement.distanceCm, measurement.strength, Status::invalid);
    }
    check(!awaitStatus(sensor, Status::stale, "invalid frames also expire").measurement,
          "expired invalid measurement suppressed");
}

void testIndependentDevices()
{
    ReplaceableDevice firstDevice;
    Pty firstPty;
    Pty secondPty;
    Sensor first("front", firstDevice.path());
    Sensor second("side", secondPty.path);
    first.start();
    second.start();
    awaitReading(first, [](const auto &reading)
    {
        return reading.status == Status::unavailable && reading.uartError == std::errc::no_such_file_or_directory;
    }, "missing UART marked unavailable");
    check(first.id() == "front" && second.id() == "side" && first.device() != second.device(), "per-sensor configuration");
    awaitStatus(second, Status::waiting, "second UART opens despite missing first UART");
    secondPty.send(makeFrame(220, 2000));
    awaitMeasurement(second, 220, 2000);

    firstDevice.pointAt(firstPty);
    awaitStatus(first, Status::waiting, "first UART appeared");
    const auto firstFrame = makeFrame(135, 1000);
    firstPty.send(firstFrame.data(), 4);
    secondPty.send(makeFrame(230, 2100));
    awaitMeasurement(second, 230, 2100);
    check(first.reading().status == Status::waiting, "partial first frame independent of second");
    firstPty.send(firstFrame.data() + 4, firstFrame.size() - 4);
    awaitMeasurement(first, 135, 1000);

    awaitStatus(first, Status::stale, "first UART stopped streaming");
    secondPty.send(makeFrame(235, 2150));
    awaitMeasurement(second, 235, 2150);
    check(first.reading().status == Status::stale, "second UART cannot refresh the first");

    firstPty.disconnect();
    const auto lost = awaitStatus(first, Status::unavailable, "first UART disconnected");
    check(!lost.measurement && !lost.receivedAt, "disconnect clears old reading");
    secondPty.send(makeFrame(240, 2200));
    awaitMeasurement(second, 240, 2200);

    Pty replacement;
    firstDevice.pointAt(replacement);
    awaitStatus(first, Status::waiting, "first UART reopened");
    replacement.send(makeFrame(175, 1500));
    awaitMeasurement(first, 175, 1500);
    first.stop();
    check(first.reading().status == Status::unavailable, "stop clears first UART state");
    secondPty.send(makeFrame(250, 2300));
    awaitMeasurement(second, 250, 2300);
}

void testBrainStream()
{
    Pty brain;
    Pty sensor;
    Pty secondSensor;
    vexpi::PacketSender packets(brain.path);
    vexpi::CommandPoller commands(packets);
    vexpi::TflunaStream stream("tfluna-1", sensor.path, packets);
    vexpi::TflunaStream secondStream("tfluna-2", secondSensor.path, packets);

    std::string transcript;
    const auto waitForPacket = [&](const char *packet)
    {
        const auto deadline = Sensor::Clock::now() + 1500ms;
        while (Sensor::Clock::now() < deadline)
        {
            commands.poll();
            transcript += brain.receive();
            const auto position = transcript.find(packet);
            if (position == 0 || (position != std::string::npos && transcript[position - 1] == '\n'))
                return;
            std::this_thread::sleep_for(vexpi::CommandPoller::kPollInterval);
        }
        throw std::runtime_error(std::string("missing Brain packet: ") + packet + "received:\n" + transcript);
    };

    waitForPacket("D,tfluna-1,0,WAITING\n");
    waitForPacket("D,tfluna-2,0,WAITING\n");
    sensor.send(makeFrame(125, 570));
    const char *validPacket = "D,tfluna-1,125,VALID\n";
    waitForPacket(validPacket);
    secondSensor.send(makeFrame(220, 1250));
    waitForPacket("D,tfluna-2,220,VALID\n");

    // PING and OTOS traffic share the same USB line while TF-Luna goes stale.
    constexpr std::uint8_t ping[] = "C,PING,42\n";
    brain.send(ping, sizeof(ping) - 1);
    const auto pose = vexpi::packet::otosPose({});
    check(packets.send(pose), "send OTOS pose alongside TF-Luna");
    waitForPacket("A,42,OK\n");
    waitForPacket(pose.c_str());
    waitForPacket("D,tfluna-1,0,STALE\n");
    const auto validPosition = transcript.find(validPacket);
    check(transcript.find(validPacket, validPosition + 1) == std::string::npos,
          "the same TF-Luna sample was transmitted more than once");

    sensor.send(makeFrame(160, 99));
    waitForPacket("D,tfluna-1,0,INVALID\n");
    sensor.send(makeFrame(160, 650));
    waitForPacket("D,tfluna-1,160,VALID\n");
    transcript.clear();
    sensor.disconnect();
    waitForPacket("D,tfluna-1,0,UNAVAILABLE\n");
    secondSensor.send(makeFrame(230, 1200));
    waitForPacket("D,tfluna-2,230,VALID\n");
}
} // namespace

int main()
{
    testFrames();
    testIndependentDevices();
    testBrainStream();
}
