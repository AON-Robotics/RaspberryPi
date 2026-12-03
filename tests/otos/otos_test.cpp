#include "vexpi/otos/otos_stream.hpp"

#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>

namespace
{
using vexpi::Otos;
using Health = Otos::Health;
using namespace std::chrono_literals;

std::atomic<int> readResult{2};
std::atomic<int> poseReadResult{2};
std::atomic<int> referenceReadResult{2};
std::atomic<int> writeResult{1};
std::atomic<uint8_t> statusByte{0};
std::atomic<uint8_t> selfTestByte{0};
std::atomic<uint8_t> firmwareVersion{0x34};
std::atomic<bool> positionChanged{false};
std::atomic<int> samples{0};
std::array<std::atomic<int>, 256> writes{};

void check(bool condition, const char *message)
{
    if (!condition)
        throw std::runtime_error(message);
}

template <typename Predicate>
void waitFor(Predicate ready, const char *message)
{
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (!ready())
    {
        check(std::chrono::steady_clock::now() < deadline, message);
        std::this_thread::sleep_for(5ms);
    }
}

bool near(float actual, float expected)
{
    return std::abs(actual - expected) < 0.00001f;
}

class PseudoTerminal
{
  public:
    PseudoTerminal()
    {
        master_ = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        check(master_ >= 0, "could not allocate a serial pseudo-terminal");
        check(::grantpt(master_) == 0 && ::unlockpt(master_) == 0,
              "could not unlock the serial pseudo-terminal");
        const char *path = ::ptsname(master_);
        check(path != nullptr, "could not resolve the serial pseudo-terminal path");
        path_ = path;
    }

    ~PseudoTerminal() { ::close(master_); }

    PseudoTerminal(const PseudoTerminal &) = delete;
    PseudoTerminal &operator=(const PseudoTerminal &) = delete;

    const std::string &path() const { return path_; }

    void expectPacket(const std::string &expected) const
    {
        std::string received;
        waitFor([&]
        {
            received += readAvailable();
            return received.find('\n') != std::string::npos;
        }, "no pose packet reached the serial endpoint");
        check(received.compare(0, received.find('\n') + 1, expected) == 0,
              "serial endpoint received the wrong pose packet");
    }

    void discardQueuedPackets() const { readAvailable(); }

    void expectQuiet() const
    {
        pollfd pending{master_, POLLIN, 0};
        check(::poll(&pending, 1, 150) == 0, "serial endpoint was active during an unhealthy read");
    }

  private:
    std::string readAvailable() const
    {
        std::string received;
        char buffer[256];
        ssize_t count = 0;
        while ((count = ::read(master_, buffer, sizeof(buffer))) > 0)
            received.append(buffer, static_cast<size_t>(count));
        // The slave may not have opened yet on the first healthy sample.
        check(count == 0 || errno == EAGAIN || errno == EIO, "failed to read the serial endpoint");
        return received;
    }

    int master_ = -1;
    std::string path_;
};

void startStream(vexpi::OtosStream &stream)
{
    writes[Otos::kRegImuCalib] = 0;
    writes[Otos::kRegReset] = 0;
    writes[Otos::kRegSelfTest] = 0;
    check(stream.initialize() && stream.configure(), "failed to set up OTOS");
    check(writes[Otos::kRegImuCalib] == 0 && writes[Otos::kRegReset] == 0 && !stream.start(),
          "initialization or configuration calibrated or reset OTOS");
    check(stream.calibrateImu() && writes[Otos::kRegImuCalib] == 1 &&
              writes[Otos::kRegReset] == 0 && !stream.start(),
          "IMU calibration reset tracking");
    check(stream.resetTracking() && writes[Otos::kRegReset] == 1, "tracking reset failed");
    check(stream.start(), "OTOS worker failed to start");
    check(!stream.initialize() && !stream.configure() && !stream.calibrateImu() &&
              !stream.resetTracking(), "setup operation was allowed while streaming");
}

void checkStartupWritesOnly()
{
    check(writes[Otos::kRegSelfTest] == 1 && writes[Otos::kRegImuCalib] == 1 &&
              writes[Otos::kRegReset] == 1, "runtime issued a self-test, calibration, or reset");
}

void testRegisters()
{
    Otos sensor("/dev/null");
    check(sensor.connected(), "product ID did not decode");
    uint8_t hwMajor = 0, hwMinor = 0, fwMajor = 0, fwMinor = 0;
    check(sensor.version(hwMajor, hwMinor, fwMajor, fwMinor) &&
              hwMajor == 1 && hwMinor == 2 && fwMajor == 3 && fwMinor == 4,
          "version nibbles did not decode");

    Otos::Pose pose;
    check(sensor.readPosition(pose) && near(pose.x, 5.0f) && near(pose.y, -2.5f) &&
              near(pose.h, -vexpi::units::kPi),
          "signed little-endian position did not decode");
    check(sensor.readVelocity(pose) && near(pose.x, -5.0f) && near(pose.y, 85 * 5.0f / 32768.0f) &&
              near(pose.h, 500.0f * vexpi::units::kPi / 180.0f),
          "velocity scales did not decode");

    const Otos::Pose unchanged{1, 2, 3};
    pose = unchanged;
    for (const int count : {-1, 0, 1, 3})
    {
        readResult = count;
        check(sensor.samplePosition(pose) == Health::I2cFailure && !sensor.readVelocity(pose),
              "incorrect I2C read message count was accepted");
        check(pose.x == unchanged.x && pose.y == unchanged.y && pose.h == unchanged.h,
              "failed read changed the pose");
    }
    check(!sensor.version(hwMajor, hwMinor, fwMajor, fwMinor) &&
              hwMajor == 1 && hwMinor == 2 && fwMajor == 3 && fwMinor == 4,
          "failed read changed version outputs");
    bool positionThrew = false;
    bool velocityThrew = false;
    try { sensor.position(); }
    catch (const std::runtime_error &) { positionThrew = true; }
    try { sensor.velocity(); }
    catch (const std::runtime_error &) { velocityThrew = true; }
    check(positionThrew && velocityThrew, "legacy getter silently accepted failed I2C read");
    readResult = 2;
    poseReadResult = 1;
    check(sensor.samplePosition(pose) == Health::I2cFailure && !sensor.readVelocity(pose) &&
              pose.x == unchanged.x && pose.y == unchanged.y && pose.h == unchanged.h,
          "failed pose register read was accepted after a healthy status read");
    poseReadResult = 2;

    for (const int count : {-1, 0, 2})
    {
        writeResult = count;
        check(!sensor.resetTracking(), "incorrect I2C write message count was accepted");
    }
    writeResult = 1;
    check(sensor.resetTracking(), "complete I2C write was rejected");

    for (const uint8_t value : {0x01, 0x02, 0x40, 0x80, 0xC3})
    {
        statusByte = value;
        Otos::Status status;
        check(sensor.readStatus(status) && status.tiltWarning == ((value & 0x01) != 0) &&
                  status.opticalWarning == ((value & 0x02) != 0) &&
                  status.opticalFatal == ((value & 0x40) != 0) &&
                  status.imuFatal == ((value & 0x80) != 0),
              "status flags did not decode");
        const Health expected = (value & 0xC0) ? Health::Fatal : Health::Warning;
        check(sensor.samplePosition(pose) == expected && !sensor.readPosition(pose) &&
                  !sensor.readVelocity(pose),
              "status did not suppress measurement");
    }
    statusByte = 0;
}

void testStream()
{
    firmwareVersion = 0x10;
    PseudoTerminal terminal;
    vexpi::PacketSender packets(terminal.path());
    vexpi::OtosStream stream("/dev/null", packets);
    startStream(stream);
    const std::string initialPacket = "O,-98.425,196.850,180.000\n";
    const std::string recoveredPacket = "O,-98.425,98.425,180.000\n";
    terminal.expectPacket(initialPacket);

    for (const uint8_t warning : {0x01, 0x02})
    {
        statusByte = warning;
        waitFor([&] { return stream.health() == Health::Warning; }, "warning was not reported");
        terminal.discardQueuedPackets();
        terminal.expectQuiet();
        check(!stream.failed(), "warning was treated as fatal");
        statusByte = 0;
        terminal.expectPacket(initialPacket);
    }

    readResult = 1;
    waitFor([&] { return stream.health() == Health::I2cFailure; }, "partial status read was not reported");
    terminal.discardQueuedPackets();
    const auto outageStart = samples.load();
    const auto outageBegan = std::chrono::steady_clock::now();
    while (samples < outageStart + 51 && !stream.failed())
    {
        terminal.expectQuiet();
        check(std::chrono::steady_clock::now() - outageBegan < 8s, "I2C retries stopped polling");
    }
    check(!stream.failed(), "I2C outage exceeded the old cutoff and halted the worker");
    check(std::chrono::steady_clock::now() - outageBegan >= 4s, "I2C retries were not paced");
    positionChanged = true;
    readResult = 2;
    terminal.expectPacket(recoveredPacket);

    for (auto *read : {&poseReadResult, &referenceReadResult})
    {
        *read = 1;
        waitFor([&] { return stream.health() == Health::I2cFailure; }, "incomplete pose or reference read was accepted");
        terminal.discardQueuedPackets();
        terminal.expectQuiet();
        *read = 2;
        terminal.expectPacket(recoveredPacket);
    }

    statusByte = 0x80;
    waitFor([&] { return stream.failed(); }, "fatal sensor status did not halt the worker");
    check(stream.health() == Health::Fatal, "fatal sensor status was misclassified");
    terminal.discardQueuedPackets();
    statusByte = 0;
    terminal.expectQuiet();
    stream.stop();
    check(!stream.start(), "worker restarted after a fatal fault without calibration and reset");
    checkStartupWritesOnly();
    positionChanged = false;
}

void testUnverifiedRecovery(uint8_t version, bool sensorRebooted)
{
    firmwareVersion = version;
    PseudoTerminal terminal;
    vexpi::PacketSender packets(terminal.path());
    vexpi::OtosStream stream("/dev/null", packets);
    startStream(stream);
    terminal.expectPacket("O,-98.425,196.850,180.000\n");

    readResult = 1;
    waitFor([&] { return stream.health() == Health::I2cFailure; }, "I2C outage was not reported");
    terminal.discardQueuedPackets();
    terminal.expectQuiet();
    if (sensorRebooted)
        selfTestByte = 0;
    readResult = 2;
    waitFor([&] { return stream.failed(); }, "worker resumed without evidence of tracking continuity");
    check(stream.health() == Health::TrackingReferenceLost, "lost tracking reference was misclassified");
    terminal.expectQuiet();
    stream.stop();
    check(!stream.start(), "worker restarted with an unverified tracking reference");
    checkStartupWritesOnly();
}

void testUnavailableSerial()
{
    firmwareVersion = 0x10;
    vexpi::PacketSender packets("/dev/null/v5");
    vexpi::OtosStream stream("/dev/null", packets);
    startStream(stream);
    const auto firstSample = samples.load();
    waitFor([&] { return samples >= firstSample + 55; }, "serial outage halted sampling");
    check(stream.health() == Health::Healthy && !stream.failed(), "serial outage changed sensor health");
    stream.stop();
    checkStartupWritesOnly();
}
} // namespace

extern "C" int __wrap_ioctl(int, unsigned long request, ...)
{
    check(request == I2C_RDWR, "unexpected ioctl request");
    va_list args;
    va_start(args, request);
    auto *transfer = va_arg(args, i2c_rdwr_ioctl_data *);
    va_end(args);

    const auto &first = transfer->msgs[0];
    check(first.addr == Otos::kAddress && first.flags == 0 && first.len > 0,
          "invalid first I2C message");
    const uint8_t reg = first.buf[0];
    if (transfer->nmsgs == 1)
    {
        check(first.len > 1, "write omitted register data");
        ++writes[reg];
        if (reg == Otos::kRegSelfTest && writeResult == 1)
            selfTestByte = 0x04;
        return writeResult;
    }

    check(transfer->nmsgs == 2 && first.len == 1, "invalid combined read");
    const auto &second = transfer->msgs[1];
    check(second.addr == Otos::kAddress && second.flags == I2C_M_RD, "invalid read message");
    std::array<uint8_t, 256> registers{};
    registers[Otos::kRegProductId] = Otos::kProductId;
    registers[Otos::kRegHwVersion] = 0x12;
    registers[Otos::kRegFwVersion] = firmwareVersion;
    registers[Otos::kRegSelfTest] = selfTestByte;
    registers[Otos::kRegStatus] = statusByte;
    registers[Otos::kRegPosXL + 1] = positionChanged ? 0x20 : 0x40; // 8192 or 16384
    registers[Otos::kRegPosXL + 3] = 0xE0; // -8192
    registers[Otos::kRegPosXL + 5] = 0x80; // -32768
    registers[Otos::kRegVelXL + 1] = 0x80; // -32768
    registers[Otos::kRegVelXL + 2] = 0x55; // 85
    registers[Otos::kRegVelXL + 5] = 0x20; // 8192
    check(static_cast<size_t>(reg) + second.len <= registers.size(), "read exceeded fake register map");
    // Even a populated buffer is untrustworthy when the transfer count is wrong.
    for (uint16_t i = 0; i < second.len; ++i)
        second.buf[i] = registers[reg + i];
    if (reg == Otos::kRegStatus)
    {
        check(second.len == 1, "status was not read separately from pose");
        ++samples;
    }
    if (reg == Otos::kRegPosXL || reg == Otos::kRegVelXL)
    {
        check(second.len == 6, "pose read did not request exactly six bytes");
        if (poseReadResult != 2)
            return poseReadResult;
    }
    if (reg == Otos::kRegSelfTest && referenceReadResult != 2)
        return referenceReadResult;
    return readResult;
}

int main()
{
    for (auto &count : writes)
        std::atomic_init(&count, 0);
    testRegisters();
    testStream();
    testUnverifiedRecovery(0x10, true);
    testUnverifiedRecovery(0x11, false);
    testUnavailableSerial();
}
