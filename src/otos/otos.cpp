#include "vexpi/otos/otos.hpp"

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <limits>
#include <stdexcept>
#include <sys/ioctl.h>
#include <thread>
#include <unistd.h>

namespace vexpi
{

Otos::Otos(const std::string &bus)
{
    fd_ = ::open(bus.c_str(), O_RDWR);
    if (fd_ < 0)
        throw std::runtime_error("cannot open " + bus + ": " + std::strerror(errno));
}

Otos::~Otos()
{
    if (fd_ >= 0)
        ::close(fd_);
}

bool Otos::connected()
{
    uint8_t id = 0;
    return readRegs(kRegProductId, &id, 1) && id == kProductId;
}

bool Otos::version(uint8_t &hwMajor, uint8_t &hwMinor, uint8_t &fwMajor, uint8_t &fwMinor)
{
    uint8_t v[2] = {0, 0};
    if (!readRegs(kRegHwVersion, v, 2))
        return false;
    hwMajor = v[0] >> 4;
    hwMinor = v[0] & 0x0F;
    fwMajor = v[1] >> 4;
    fwMinor = v[1] & 0x0F;
    return true;
}

bool Otos::selfTest()
{
    if (!writeReg(kRegSelfTest, 0x01))
        return false;
    for (int i = 0; i < 10; i++)
    {
        sleepMs(5);
        uint8_t v = 0;
        if (!readRegs(kRegSelfTest, &v, 1))
            return false;
        if (v & 0x02) // in progress
            continue;
        return (v & 0x04) != 0; // pass bit
    }
    return false;
}

bool Otos::calibrateImu(uint8_t numSamples)
{
    if (!writeReg(kRegImuCalib, numSamples))
        return false;
    sleepMs(3);
    for (int attempts = numSamples; attempts > 0; attempts--)
    {
        uint8_t remaining = 0;
        if (!readRegs(kRegImuCalib, &remaining, 1))
            return false;
        if (remaining == 0)
            return true;
        sleepMs(3);
    }
    return false;
}

bool Otos::resetTracking() { return writeReg(kRegReset, 0x01); }

bool Otos::isPositionRepresentable(const Pose &p)
{
    // The upper bound is exclusive. packPose truncates toward zero.
    const auto fits = [](float value, float scale)
    {
        const float raw = value / scale;
        return raw >= std::numeric_limits<int16_t>::min() &&
               raw < std::numeric_limits<int16_t>::max() + 1;
    };
    return fits(p.x, kInt16ToMeter) && fits(p.y, kInt16ToMeter) && fits(p.h, kInt16ToRad);
}

bool Otos::setPosition(const Pose &p)
{
    if (!isPositionRepresentable(p))
        return false;
    uint8_t raw[6];
    packPose(raw, p);
    return writeRegs(kRegPosXL, raw, sizeof(raw));
}

bool Otos::setLinearScalar(float scalar)
{
    if (!std::isfinite(scalar) || scalar < kMinScalar || scalar > kMaxScalar)
        return false;
    return writeReg(kRegScalarLinear, encodeScalar(scalar));
}

bool Otos::setAngularScalar(float scalar)
{
    if (!std::isfinite(scalar) || scalar < kMinScalar || scalar > kMaxScalar)
        return false;
    return writeReg(kRegScalarAngular, encodeScalar(scalar));
}

bool Otos::setOffset(const Pose &p)
{
    const auto representable = [](float value, float scale)
    {
        const float raw = value / scale;
        return std::isfinite(raw) && raw >= std::numeric_limits<int16_t>::min() &&
               raw <= std::numeric_limits<int16_t>::max();
    };
    if (!representable(p.x, kInt16ToMeter) || !representable(p.y, kInt16ToMeter) ||
        !representable(p.h, kInt16ToRad))
        return false;

    uint8_t raw[6];
    packPose(raw, p);
    return writeRegs(kRegOffXL, raw, 6);
}

bool Otos::readStatus(Status &out)
{
    uint8_t v = 0;
    if (!readRegs(kRegStatus, &v, 1))
        return false;
    out = decodeStatus(v);
    return true;
}

Otos::Health Otos::checkTrackingReference()
{
    uint8_t selfTest = 0;
    if (!readRegs(kRegSelfTest, &selfTest, 1))
        return Health::I2cFailure;
    return (selfTest & 0x0F) == 0x04 ? Health::Healthy : Health::TrackingReferenceLost;
}

Otos::Status Otos::decodeStatus(uint8_t raw)
{
    return {(raw & 0x01) != 0, (raw & 0x02) != 0, (raw & 0x40) != 0, (raw & 0x80) != 0};
}

Otos::Health Otos::samplePosition(Pose &out)
{
    return samplePose(kRegPosXL, kInt16ToMeter, kInt16ToRad, out);
}

bool Otos::readPosition(Pose &out)
{
    return samplePosition(out) == Health::Healthy;
}

bool Otos::readVelocity(Pose &out)
{
    return samplePose(kRegVelXL, kInt16ToMps, kInt16ToRps, out) == Health::Healthy;
}

Otos::Pose Otos::position()
{
    Pose pose;
    if (!readPosition(pose))
        throw std::runtime_error("OTOS position unavailable");
    return pose;
}

Otos::Pose Otos::velocity()
{
    Pose pose;
    if (!readVelocity(pose))
        throw std::runtime_error("OTOS velocity unavailable");
    return pose;
}

uint8_t Otos::encodeScalar(float scalar)
{
    return static_cast<uint8_t>(static_cast<int8_t>(std::lround((scalar - 1.0f) * 1000.0f)));
}

void Otos::packPose(uint8_t *raw, const Pose &p)
{
    int16_t x = static_cast<int16_t>(p.x / kInt16ToMeter);
    int16_t y = static_cast<int16_t>(p.y / kInt16ToMeter);
    int16_t h = static_cast<int16_t>(p.h / kInt16ToRad);
    raw[0] = x & 0xFF;
    raw[1] = (x >> 8) & 0xFF;
    raw[2] = y & 0xFF;
    raw[3] = (y >> 8) & 0xFF;
    raw[4] = h & 0xFF;
    raw[5] = (h >> 8) & 0xFF;
}

Otos::Pose Otos::decodePose(const uint8_t *raw, float xyScale, float hScale)
{
    return {static_cast<int16_t>((raw[1] << 8) | raw[0]) * xyScale,
            static_cast<int16_t>((raw[3] << 8) | raw[2]) * xyScale,
            static_cast<int16_t>((raw[5] << 8) | raw[4]) * hScale};
}

Otos::Health Otos::samplePose(uint8_t reg, float xyScale, float hScale, Pose &out)
{
    Status status;
    if (!readStatus(status))
        return Health::I2cFailure;
    if (!status.ok())
        return Health::Fatal;
    if (status.tiltWarning || status.opticalWarning)
        return Health::Warning;

    uint8_t raw[6] = {};
    if (!readRegs(reg, raw, sizeof(raw)))
        return Health::I2cFailure;
    const Pose pose = decodePose(raw, xyScale, hScale);
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.h))
        return Health::InvalidMeasurement;
    out = pose;
    return Health::Healthy;
}

bool Otos::readRegs(uint8_t reg, uint8_t *buf, size_t len)
{
    i2c_msg msgs[2];
    msgs[0].addr = kAddress;
    msgs[0].flags = 0;
    msgs[0].len = 1;
    msgs[0].buf = &reg;
    msgs[1].addr = kAddress;
    msgs[1].flags = I2C_M_RD;
    msgs[1].len = static_cast<uint16_t>(len);
    msgs[1].buf = buf;

    i2c_rdwr_ioctl_data xfer{msgs, 2};
    return ::ioctl(fd_, I2C_RDWR, &xfer) == 2;
}

bool Otos::writeRegs(uint8_t reg, const uint8_t *data, size_t len)
{
    uint8_t out[16];
    if (len + 1 > sizeof(out))
        return false;
    out[0] = reg;
    std::memcpy(out + 1, data, len);

    i2c_msg msg;
    msg.addr = kAddress;
    msg.flags = 0;
    msg.len = static_cast<uint16_t>(len + 1);
    msg.buf = out;

    i2c_rdwr_ioctl_data xfer{&msg, 1};
    return ::ioctl(fd_, I2C_RDWR, &xfer) == 1;
}

bool Otos::writeReg(uint8_t reg, uint8_t value) { return writeRegs(reg, &value, 1); }

void Otos::sleepMs(int ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

} // namespace vexpi
