#include "vexpi/otos/otos_stream.hpp"

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <stdexcept>
#include <thread>

namespace
{
using vexpi::Otos;
using Health = Otos::Health;
using namespace std::chrono_literals;

std::atomic<int> readResult{2};
std::atomic<int> writeResult{1};
std::atomic<uint8_t> statusByte{0};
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
    // A path below /dev/null cannot be opened as a serial device.
    vexpi::PacketSender packets("/dev/null/v5");
    vexpi::OtosStream stream("/dev/null", packets);
    writes[Otos::kRegReset] = 0;

    check(stream.initialize() && stream.configure(), "failed to set up OTOS");
    check(writes[Otos::kRegImuCalib] == 0 && writes[Otos::kRegReset] == 0 && !stream.start(),
          "initialization or configuration calibrated or reset OTOS");
    check(stream.calibrateImu() && writes[Otos::kRegImuCalib] == 1 &&
              writes[Otos::kRegReset] == 0 && !stream.start(),
          "IMU calibration reset tracking");
    check(stream.resetTracking() && writes[Otos::kRegReset] == 1, "tracking reset failed");

    statusByte = 0x01;
    const auto warningStart = samples.load();
    check(stream.start(), "warning test worker failed to start");
    check(!stream.initialize() && !stream.configure() && !stream.calibrateImu() &&
              !stream.resetTracking(),
          "setup operation was allowed while streaming");
    waitFor([&] { return samples >= warningStart + 55; }, "warning halted polling");
    check(stream.health() == Health::Warning && !stream.failed(), "warning was treated as fatal");

    statusByte = 0;
    waitFor([&] { return stream.health() == Health::Healthy; }, "sensor did not recover from warning");

    readResult = 1;
    waitFor([&] { return stream.health() == Health::I2cFailure; }, "partial I2C read was not reported");
    check(!stream.failed(), "temporary I2C failure halted worker");
    const auto partialStart = samples.load();
    waitFor([&] { return samples >= partialStart + 30; }, "worker stopped on partial reads");

    readResult = 2;
    waitFor([&] { return stream.health() == Health::Healthy; }, "I2C read did not recover");
    const auto serialFailureStart = samples.load();
    waitFor([&] { return samples >= serialFailureStart + 55; }, "serial outage halted sampling");
    check(stream.health() == Health::Healthy && !stream.failed(), "serial outage changed sensor health");

    const auto secondFaultStart = samples.load();
    statusByte = 0x40;
    waitFor([&] { return samples >= secondFaultStart + 30; }, "recovery did not clear failure streak");
    check(stream.health() == Health::Fatal && !stream.failed(), "worker latched nonconsecutive faults");
    stream.stop();

    for (const auto failure : {Health::Fatal, Health::I2cFailure})
    {
        statusByte = failure == Health::Fatal ? 0x80 : 0;
        readResult = failure == Health::I2cFailure ? 1 : 2;
        const auto failureStart = samples.load();
        check(stream.start(), "persistent failure test worker failed to start");
        waitFor([&] { return stream.failed(); }, "persistent failure was not latched");
        stream.stop();
        check(stream.health() == failure && samples == failureStart + 50,
              "persistent failure stopped at the wrong threshold");
    }
    check(writes[Otos::kRegImuCalib] == 1 && writes[Otos::kRegReset] == 1,
          "runtime issued a calibration or reset");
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
        return writeResult;
    }

    check(transfer->nmsgs == 2 && first.len == 1, "invalid combined read");
    const auto &second = transfer->msgs[1];
    check(second.addr == Otos::kAddress && second.flags == I2C_M_RD, "invalid read message");
    std::array<uint8_t, 256> registers{};
    registers[Otos::kRegProductId] = Otos::kProductId;
    registers[Otos::kRegHwVersion] = 0x12;
    registers[Otos::kRegFwVersion] = 0x34;
    registers[Otos::kRegSelfTest] = 0x04;
    registers[Otos::kRegStatus] = statusByte;
    registers[Otos::kRegPosXL + 1] = 0x40; // 16384
    registers[Otos::kRegPosXL + 3] = 0xE0; // -8192
    registers[Otos::kRegPosXL + 5] = 0x80; // -32768
    registers[Otos::kRegVelXL + 1] = 0x80; // -32768
    registers[Otos::kRegVelXL + 2] = 0x55; // 85
    registers[Otos::kRegVelXL + 5] = 0x20; // 8192
    check(static_cast<size_t>(reg) + second.len <= registers.size(), "read exceeded fake register map");
    // Even a populated buffer is untrustworthy when the transfer count is wrong.
    for (uint16_t i = 0; i < second.len; ++i)
        second.buf[i] = registers[reg + i];
    if (reg == Otos::kRegStatus && second.len > 1)
        ++samples;
    return readResult;
}

int main()
{
    for (auto &count : writes)
        std::atomic_init(&count, 0);
    testRegisters();
    testStream();
}
