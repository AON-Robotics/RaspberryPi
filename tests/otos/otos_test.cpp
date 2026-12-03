#include "vexpi/commands/v5_commands.hpp"
#include "vexpi/otos/otos_stream.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdlib>
#include <fcntl.h>
#include <future>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <limits>
#include <poll.h>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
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
std::atomic<int> blockedWrite{-1};
std::atomic<bool> writeInProgress{false};
std::atomic<bool> blockStatusRead{false};
std::atomic<bool> statusReadInProgress{false};
std::atomic<bool> modelPoseWrites{false};
std::array<uint8_t, 6> positionBytes{};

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
        check(::mkdtemp(directory_) != nullptr, "could not create serial directory");
        path_ = std::string(directory_) + "/port";
        plug();
    }

    ~PseudoTerminal()
    {
        unplug();
        ::rmdir(directory_);
    }

    PseudoTerminal(const PseudoTerminal &) = delete;
    PseudoTerminal &operator=(const PseudoTerminal &) = delete;

    void plug()
    {
        master_ = ::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
        check(master_ >= 0, "could not allocate a serial pseudo-terminal");
        check(::grantpt(master_) == 0 && ::unlockpt(master_) == 0,
              "could not unlock the serial pseudo-terminal");
        const char *path = ::ptsname(master_);
        check(path && ::symlink(path, path_.c_str()) == 0, "could not link the serial endpoint");
    }

    void unplug()
    {
        if (master_ >= 0)
            ::close(std::exchange(master_, -1));
        ::unlink(path_.c_str());
    }

    const std::string &path() const { return path_; }

    void send(std::string_view bytes) const
    {
        check(::write(master_, bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size()),
              "could not send Brain request");
    }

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

  private:
    char directory_[32] = "/tmp/vexpi-otos-XXXXXX";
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
    const int positionWrites = writes[Otos::kRegPosXL];
    check(!sensor.setPosition({10.0f, 0.0f, 0.0f}) &&
              !sensor.setPosition({0.0f, std::numeric_limits<float>::infinity(), 0.0f}) &&
              !sensor.setPosition({0.0f, 0.0f, std::numeric_limits<float>::quiet_NaN()}) &&
              writes[Otos::kRegPosXL] == positionWrites, "invalid SI pose reached the driver write");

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

class CommandSession
{
  public:
    explicit CommandSession(bool sensorAvailable = true)
        : otos(sensorAvailable ? std::make_shared<vexpi::OtosStream>("/dev/null", packets) : nullptr),
          commands(packets, dispatcher(otos))
    {
        commands.poll();
    }

    void send(std::string_view command) { terminal.send(command); }

    std::string receiveUntil(std::string_view last, std::string received = {})
    {
        const std::string failure = "missing wire data " + std::string(last);
        waitFor([&]
        {
            commands.poll();
            received += terminal.readAvailable();
            return received.find(last) != std::string::npos;
        }, failure.c_str());
        return received;
    }

    void expect(std::string_view command, std::string_view response)
    {
        send(command);
        receiveUntil(response);
    }

    PseudoTerminal terminal;
    vexpi::PacketSender packets{terminal.path()};
    std::shared_ptr<vexpi::OtosStream> otos;
    vexpi::CommandPoller commands;

  private:
    static vexpi::CommandDispatcher dispatcher(const std::shared_ptr<vexpi::OtosStream> &otos)
    {
        vexpi::CommandDispatcher result;
        vexpi::registerOtosCommands(result, [otos] { return otos; });
        return result;
    }
};

void testUnavailableCommands()
{
    CommandSession session(false);
    session.expect("C,GET_STATUS,1\n", "A,1,OK,OTOS,0,UNKNOWN,0,NOT_STARTED,STOPPED,0\n");
    session.expect("C,RESET_TRACKING,2\n", "A,2,ERR,OTOS_UNAVAILABLE\n");
    session.expect("C,SET_POSE,3,0,0,0\n", "A,3,ERR,OTOS_UNAVAILABLE\n");
    session.expect("C,PING,4\n", "A,4,OK\n");
}

void testCalibrationStatus()
{
    firmwareVersion = 0x10;
    CommandSession session;
    check(session.otos->initialize() && session.otos->configure(), "initialize OTOS for calibration");
    blockedWrite = Otos::kRegImuCalib;
    auto calibration = std::async(std::launch::async, [&] { return session.otos->calibrateImu(); });
    waitFor([] { return writeInProgress.load(); }, "calibration test did not reach the sensor");
    session.expect("C,GET_STATUS,1\n", "A,1,OK,OTOS,1,UNKNOWN,1,IN_PROGRESS,STOPPED,1\n");
    session.expect("C,RESET_TRACKING,2\n", "A,2,ERR,OTOS_UNAVAILABLE\n");
    session.expect("C,PING,3\n", "A,3,OK\n");
    writeResult = 0;
    blockedWrite = -1;
    check(!calibration.get(), "failed calibration write was accepted");
    writeResult = 1;
    session.expect("C,GET_STATUS,4\n", "A,4,OK,OTOS,1,UNKNOWN,1,FAILED,STOPPED,1\n");
}

void checkAckBeforePose(CommandSession &session, std::string_view ack, std::string_view pose,
                        std::string_view oldPose)
{
    auto received = session.receiveUntil(ack);
    const auto offset = received.find(ack) + ack.size();
    received.erase(0, offset);
    if (received.find(pose) == std::string::npos)
        received = session.receiveUntil(pose, std::move(received));
    check(received.find(pose) == 0 && received.find(oldPose) == std::string::npos,
          "first pose after the successful mutation ACK was stale");
}

void testOtosCommands()
{
    firmwareVersion = 0x10;
    positionBytes = {0, 0x40, 0, 0xE0, 0, 0x80};
    CommandSession session;
    session.expect("C,GET_STATUS,1\n", "A,1,OK,OTOS,0,UNKNOWN,0,NOT_STARTED,STOPPED,0\n");
    startStream(*session.otos);
    modelPoseWrites = true;
    writes[Otos::kRegPosXL] = 0;
    constexpr auto initial = "O,-98.425,196.850,180.000\n";
    constexpr auto origin = "O,0.000,0.000,-0.000\n";
    constexpr auto target = "O,98.425,-196.850,90.000\n";
    session.receiveUntil(initial);
    session.expect("C,GET_STATUS,2\n", "A,2,OK,OTOS,1,HEALTHY,1,COMPLETE,ACTIVE,1\n");

    const std::string_view invalid[] = {"", "1,2", "1,2,3,4", "1,,2", "1,2,3,", " 1,2,3",
        "1 ,2,3", "+1,2,3", "0x1p1,2,3", "1,2x,3", "nan,2,3", "1,inf,3", "1,2,-Infinity",
        "1e999,2,3", "393.7,0,0", "0,-393.70001,0", "0,0,180.00001", "0,0,-180.00001"};
    for (const auto arguments : invalid)
        session.expect("C,SET_POSE,3," + std::string(arguments) + '\n', "A,3,ERR,INVALID_ARGUMENTS\n");
    session.expect("C,SET_POSE,3\n", "A,3,ERR,INVALID_ARGUMENTS\n");
    session.expect("C,RESET_TRACKING,3,\n", "A,3,ERR,INVALID_ARGUMENTS\n");
    session.expect("C,GET_STATUS,3,0\n", "A,3,ERR,INVALID_ARGUMENTS\n");
    check(writes[Otos::kRegPosXL] == 0 && writes[Otos::kRegReset] == 1, "invalid arguments changed OTOS");

    blockedWrite = Otos::kRegReset;
    session.send("C,RESET_TRACKING,0010\n");
    auto pollWhile = [&session](const std::atomic<bool> &ready)
    {
        waitFor([&]
        {
            session.commands.poll();
            return ready.load();
        }, "OTOS worker did not enter the blocked I2C transaction");
    };
    pollWhile(writeInProgress);
    session.send("C,PING,4\nC,GET_STATUS,5\nC,RESET_TRACKING,10\nC,SET_POSE,11,0,0,0\n");
    const auto pending = session.receiveUntil("A,11,ERR,BUSY\n");
    check(pending.find("A,4,OK\n") != std::string::npos &&
              pending.find("A,5,OK,OTOS,1,HEALTHY,1,COMPLETE,PAUSED,1\n") != std::string::npos &&
              pending.find("A,10,ERR,DUPLICATE_REQUEST\n") != std::string::npos &&
              pending.find("A,0010,OK\n") == std::string::npos,
          "blocked reset did not preserve polling, report status and wait for hardware");
    blockedWrite = -1;
    checkAckBeforePose(session, "A,0010,OK\n", origin, initial);
    session.expect("C,SET_POSE,010,0,0,0\n", "A,010,ERR,DUPLICATE_REQUEST\n");
    check(writes[Otos::kRegReset] == 2 && writes[Otos::kRegPosXL] == 0, "duplicate mutated OTOS");

    session.send("C,SET_POSE,12,9.8425e1,-196.850,90\n");
    checkAckBeforePose(session, "A,12,OK\n", target, origin);
    session.send("C,SET_POSE,13,-393.7,393.69999999,-180\n");
    checkAckBeforePose(session, "A,13,OK\n", "O,-393.700,393.688,180.000\n", target);
    session.expect("C,RESET_TRACKING,12\n", "A,12,ERR,DUPLICATE_REQUEST\n");

    writeResult = 0;
    session.expect("C,RESET_TRACKING,14\n", "A,14,ERR,HARDWARE_FAILURE\n");
    readResult = 1;
    session.expect("C,GET_STATUS,15\n", "A,15,OK,OTOS,0,I2C_FAILURE,1,COMPLETE,PAUSED,1\n");
    session.expect("C,SET_POSE,14,0,0,0\n", "A,14,ERR,DUPLICATE_REQUEST\n");
    session.expect("C,RESET_TRACKING,16\n", "A,16,ERR,OTOS_UNAVAILABLE\n");
    readResult = 2;
    waitFor([&] { return session.otos->health() == Health::Healthy; }, "reset write failure did not recover");
    session.expect("C,SET_POSE,16,0,0,0\n", "A,16,ERR,HARDWARE_FAILURE\n");
    writeResult = 1;
    waitFor([&] { return session.otos->health() == Health::Healthy; }, "pose write failure did not recover");
    check(writes[Otos::kRegReset] == 3 && writes[Otos::kRegPosXL] == 3, "hardware failure retried a mutation");

    blockStatusRead = true;
    pollWhile(statusReadInProgress);
    session.send("C,RESET_TRACKING,17\nC,GET_STATUS,18\n");
    session.receiveUntil("A,18,OK,OTOS,1,HEALTHY,1,COMPLETE,PAUSED,1\n");
    statusByte = 0x01;
    blockStatusRead = false;
    session.receiveUntil("A,17,ERR,OTOS_UNHEALTHY\n");
    check(writes[Otos::kRegReset] == 3, "worker wrote to OTOS without rechecking sensor health");
    session.expect("C,RESET_TRACKING,19\n", "A,19,ERR,OTOS_UNHEALTHY\n");
    session.expect("C,GET_STATUS,20\n", "A,20,OK,OTOS,1,WARNING,1,COMPLETE,PAUSED,1\n");

    statusByte = 0x80;
    waitFor([&] { return session.otos->failed(); }, "fatal OTOS condition did not halt");
    session.expect("C,GET_STATUS,21\n", "A,21,OK,OTOS,1,FATAL,1,COMPLETE,HALTED,1\n");
    session.expect("C,SET_POSE,22,0,0,0\n", "A,22,ERR,OTOS_UNHEALTHY\n");
    session.otos->stop();
    check(writes[Otos::kRegImuCalib] == 1 && writes[Otos::kRegSelfTest] == 1,
          "runtime mutation or error reran startup");
    statusByte = 0;
    modelPoseWrites = false;
}

void testUnsupportedSetPose()
{
    firmwareVersion = 0x11;
    CommandSession session;
    startStream(*session.otos);
    session.receiveUntil("O,-98.425,196.850,180.000\n");
    const int poseWrites = writes[Otos::kRegPosXL];
    session.expect("C,GET_STATUS,1\n", "A,1,OK,OTOS,1,HEALTHY,1,COMPLETE,ACTIVE,0\n");
    session.expect("C,SET_POSE,2,0,0,0\n", "A,2,ERR,UNSUPPORTED\n");
    check(writes[Otos::kRegPosXL] == poseWrites, "unverified firmware received a set-pose write");
}

void testCommandDisconnect()
{
    firmwareVersion = 0x10;
    positionBytes = {0, 0x40, 0, 0xE0, 0, 0x80};
    CommandSession session;
    startStream(*session.otos);
    modelPoseWrites = true;
    session.receiveUntil("O,-98.425,196.850,180.000\n");

    blockStatusRead = true;
    waitFor([] { return statusReadInProgress.load(); }, "did not block pre-mutation sampling");
    session.send("C,RESET_TRACKING,1\nC,GET_STATUS,2\n");
    session.receiveUntil("A,2,OK,OTOS,1,HEALTHY,1,COMPLETE,PAUSED,1\n");
    session.terminal.unplug();
    blockStatusRead = false;
    waitFor([&] { return session.otos->status().streaming == vexpi::OtosStream::Streaming::active; },
            "worker did not resume after a pending command lost its connection");
    check(writes[Otos::kRegReset] == 1, "worker executed a queued command after USB unplug");

    session.terminal.plug();
    session.receiveUntil("O,-98.425,196.850,180.000\n");
    blockedWrite = Otos::kRegReset;
    session.send("C,RESET_TRACKING,1\n");
    waitFor([&]
    {
        session.commands.poll();
        return writeInProgress.load();
    }, "USB unplug test did not reach the I2C write");
    session.terminal.unplug();
    session.commands.poll();
    session.terminal.plug();
    // Let the serial poller open the next connection while I2C is still blocked.
    const auto deadline = std::chrono::steady_clock::now() + 1100ms;
    do
    {
        session.commands.poll();
        std::this_thread::sleep_for(5ms);
    } while (std::chrono::steady_clock::now() < deadline);
    session.expect("C,PING,2\n", "A,2,OK\n");
    blockedWrite = -1;
    const auto received = session.receiveUntil("O,0.000,0.000,-0.000\n");
    check(received.find("A,1,") == std::string::npos && writes[Otos::kRegReset] == 2,
          "reconnected link received a stale reply or replayed an in-flight reset");
    session.expect("C,SET_POSE,1,0,0,0\n", "A,1,OK\n");
    session.otos->stop();
    check(writes[Otos::kRegImuCalib] == 1, "reconnection caused IMU calibration");
    modelPoseWrites = false;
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
        if (blockedWrite == reg)
        {
            writeInProgress = true;
            waitFor([&] { return blockedWrite != reg; }, "test did not unblock I2C write");
            writeInProgress = false;
        }
        if (reg == Otos::kRegSelfTest && writeResult == 1)
            selfTestByte = 0x04;
        if (reg == Otos::kRegReset)
        {
            check(first.len == 2 && first.buf[1] == 1, "reset did not write the tracking bit");
            if (modelPoseWrites && writeResult == 1)
                positionBytes.fill(0);
        }
        if (reg == Otos::kRegPosXL)
        {
            check(first.len == 7, "set pose must burst write all six position bytes");
            if (modelPoseWrites && writeResult == 1)
                std::copy_n(first.buf + 1, positionBytes.size(), positionBytes.begin());
        }
        return writeResult;
    }

    check(transfer->nmsgs == 2 && first.len == 1, "invalid combined read");
    const auto &second = transfer->msgs[1];
    check(second.addr == Otos::kAddress && second.flags == I2C_M_RD, "invalid read message");
    if (reg == Otos::kRegStatus && blockStatusRead)
    {
        statusReadInProgress = true;
        waitFor([] { return !blockStatusRead.load(); }, "test did not unblock the OTOS status read");
        statusReadInProgress = false;
    }
    std::array<uint8_t, 256> registers{};
    registers[Otos::kRegProductId] = Otos::kProductId;
    registers[Otos::kRegHwVersion] = 0x12;
    registers[Otos::kRegFwVersion] = firmwareVersion;
    registers[Otos::kRegSelfTest] = selfTestByte;
    registers[Otos::kRegStatus] = statusByte;
    registers[Otos::kRegPosXL + 1] = positionChanged ? 0x20 : 0x40; // 8192 or 16384
    registers[Otos::kRegPosXL + 3] = 0xE0; // -8192
    registers[Otos::kRegPosXL + 5] = 0x80; // -32768
    if (modelPoseWrites)
        std::copy(positionBytes.begin(), positionBytes.end(), registers.begin() + Otos::kRegPosXL);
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
    testUnavailableCommands();
    testCalibrationStatus();
    testOtosCommands();
    testUnsupportedSetPose();
    testCommandDisconnect();
}
