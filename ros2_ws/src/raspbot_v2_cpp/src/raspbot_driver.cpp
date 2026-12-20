#include "raspbot_v2/raspbot_driver.hpp"

#include <cerrno>
#include <cstring>
#include <sstream>
#include <utility>
#include <vector>

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace raspbot_v2
{

RaspbotDriver::RaspbotDriver(std::string device, const std::uint8_t address)
: device_(std::move(device)), address_(address)
{
}

RaspbotDriver::~RaspbotDriver()
{
  // Best-effort stop before releasing the bus. Do not throw from destructor.
  if (isOpen()) {
    (void)stopAllMotors();
  }
  close();
}

bool RaspbotDriver::open()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (fd_ >= 0) {
    return true;
  }

  fd_ = ::open(device_.c_str(), O_RDWR | O_CLOEXEC);
  if (fd_ < 0) {
    setError("open(" + device_ + "): " + std::strerror(errno));
    return false;
  }

  if (::ioctl(fd_, I2C_SLAVE, address_) < 0) {
    setError("I2C_SLAVE address 0x" + [&]() {
      std::ostringstream stream;
      stream << std::hex << static_cast<int>(address_);
      return stream.str();
    }() + ": " + std::strerror(errno));
    ::close(fd_);
    fd_ = -1;
    return false;
  }

  last_error_.clear();
  return true;
}

void RaspbotDriver::close() noexcept
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool RaspbotDriver::isOpen() const noexcept
{
  std::lock_guard<std::mutex> lock(mutex_);
  return fd_ >= 0;
}

std::string RaspbotDriver::lastError() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return last_error_;
}

void RaspbotDriver::setError(const std::string & message)
{
  last_error_ = message;
}

bool RaspbotDriver::writeRegister(
  const std::uint8_t reg, const std::uint8_t * data, const std::size_t length)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (fd_ < 0) {
    setError("I2C device is not open");
    return false;
  }
  if (length > 32U) {
    setError("I2C payload exceeds conservative 32-byte limit");
    return false;
  }

  std::vector<std::uint8_t> packet;
  packet.reserve(length + 1U);
  packet.push_back(reg);
  packet.insert(packet.end(), data, data + length);

  const auto written = ::write(fd_, packet.data(), packet.size());
  if (written != static_cast<ssize_t>(packet.size())) {
    setError("I2C write register 0x" + [&]() {
      std::ostringstream stream;
      stream << std::hex << static_cast<int>(reg);
      return stream.str();
    }() + ": " + (written < 0 ? std::strerror(errno) : "short write"));
    return false;
  }
  last_error_.clear();
  return true;
}

bool RaspbotDriver::readRegister(
  const std::uint8_t reg, std::uint8_t * data, const std::size_t length)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (fd_ < 0) {
    setError("I2C device is not open");
    return false;
  }
  if (length == 0U || length > 32U) {
    setError("Invalid I2C read length");
    return false;
  }

  // Combined transaction: write register pointer, repeated-start, then read.
  // The supplied protocol specifies register reads but not the bus-level
  // repeated-start detail; verify this transaction against the board firmware.
  std::uint8_t register_byte = reg;
  i2c_msg messages[2]{};
  messages[0].addr = address_;
  messages[0].flags = 0;
  messages[0].len = 1;
  messages[0].buf = &register_byte;
  messages[1].addr = address_;
  messages[1].flags = I2C_M_RD;
  messages[1].len = static_cast<__u16>(length);
  messages[1].buf = data;

  i2c_rdwr_ioctl_data transaction{};
  transaction.msgs = messages;
  transaction.nmsgs = 2;
  if (::ioctl(fd_, I2C_RDWR, &transaction) < 0) {
    setError("I2C read register failed: " + std::string(std::strerror(errno)));
    return false;
  }
  last_error_.clear();
  return true;
}

bool RaspbotDriver::setMotor(
  const std::uint8_t motor_id, const std::uint8_t direction, const std::uint8_t speed)
{
  if (motor_id > 3U || direction > 1U) {
    std::lock_guard<std::mutex> lock(mutex_);
    setError("Motor ID must be 0..3 and direction must be 0 or 1");
    return false;
  }
  const std::uint8_t payload[3]{motor_id, direction, speed};
  return writeRegister(kRegMotor, payload, sizeof(payload));
}

bool RaspbotDriver::stopAllMotors()
{
  bool success = true;
  std::string first_error;
  // Attempt every motor even if one write fails.
  for (std::uint8_t motor = 0; motor < 4U; ++motor) {
    if (!setMotor(motor, 0U, 0U)) {
      success = false;
      if (first_error.empty()) {
        first_error = lastError();
      }
    }
  }
  if (!success) {
    std::lock_guard<std::mutex> lock(mutex_);
    last_error_ = first_error;
  }
  return success;
}

bool RaspbotDriver::setServo(const std::uint8_t servo_id, const std::uint8_t angle)
{
  if (servo_id < 1U || servo_id > 2U || angle > 180U) {
    std::lock_guard<std::mutex> lock(mutex_);
    setError("Servo ID must be 1..2 and angle must be 0..180");
    return false;
  }
  const std::uint8_t payload[2]{servo_id, angle};
  return writeRegister(kRegServo, payload, sizeof(payload));
}

bool RaspbotDriver::setBuzzer(const bool enabled)
{
  const std::uint8_t payload[1]{static_cast<std::uint8_t>(enabled ? 1U : 0U)};
  return writeRegister(kRegBuzzer, payload, sizeof(payload));
}

bool RaspbotDriver::enableUltrasonic(const bool enabled)
{
  const std::uint8_t payload[1]{static_cast<std::uint8_t>(enabled ? 1U : 0U)};
  return writeRegister(kRegUltrasonicEnable, payload, sizeof(payload));
}

bool RaspbotDriver::readInfraredSensors(std::uint8_t & value)
{
  return readRegister(kRegInfraredData, &value, 1U);
}

bool RaspbotDriver::readUltrasonicDistanceMm(std::uint16_t & distance_mm)
{
  std::uint8_t low = 0;
  std::uint8_t high = 0;
  if (!readRegister(kRegUltrasonicLow, &low, 1U) ||
    !readRegister(kRegUltrasonicHigh, &high, 1U))
  {
    return false;
  }
  distance_mm = static_cast<std::uint16_t>(
    (static_cast<std::uint16_t>(high) << 8U) | static_cast<std::uint16_t>(low));
  return true;
}

}  // namespace raspbot_v2
