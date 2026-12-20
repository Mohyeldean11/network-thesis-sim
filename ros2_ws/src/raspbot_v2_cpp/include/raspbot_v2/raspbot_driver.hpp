#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>

namespace raspbot_v2
{

/**
 * Minimal C++ driver for the Yahboom Raspbot V2 expansion-board coprocessor.
 *
 * Protocol source: "Main control board and expansion board i2c protocol.pdf".
 * I2C address: 0x2B. Register/payload definitions are taken from that document.
 *
 * The driver intentionally does not assume a Mecanum wheel layout. Motor IDs
 * 0..3 are exposed exactly as documented (L1, L2, R1, R2).
 */
class RaspbotDriver
{
public:
  static constexpr std::uint8_t kDefaultI2cAddress = 0x2B;
  static constexpr std::uint8_t kRegMotor = 0x01;
  static constexpr std::uint8_t kRegServo = 0x02;
  static constexpr std::uint8_t kRegBuzzer = 0x06;
  static constexpr std::uint8_t kRegUltrasonicEnable = 0x07;
  static constexpr std::uint8_t kRegInfraredData = 0x0A;
  static constexpr std::uint8_t kRegUltrasonicLow = 0x1A;
  static constexpr std::uint8_t kRegUltrasonicHigh = 0x1B;

  explicit RaspbotDriver(
    std::string device = "/dev/i2c-1",
    std::uint8_t address = kDefaultI2cAddress);
  ~RaspbotDriver();

  RaspbotDriver(const RaspbotDriver &) = delete;
  RaspbotDriver & operator=(const RaspbotDriver &) = delete;

  bool open();
  void close() noexcept;
  bool isOpen() const noexcept;
  std::string lastError() const;

  // Motor IDs: 0=L1, 1=L2, 2=R1, 3=R2. Direction: 0=forward, 1=backward.
  bool setMotor(std::uint8_t motor_id, std::uint8_t direction, std::uint8_t speed);
  // Sends speed=0 to all four motors. The protocol does not document a separate
  // brake/coast command; verify the board's behavior during a safely supported test.
  bool stopAllMotors();

  // Servo IDs are 1..2; angle is 0..180 degrees.
  bool setServo(std::uint8_t servo_id, std::uint8_t angle);

  bool setBuzzer(bool enabled);
  bool enableUltrasonic(bool enabled);
  bool readInfraredSensors(std::uint8_t & value);
  bool readUltrasonicDistanceMm(std::uint16_t & distance_mm);

private:
  bool writeRegister(std::uint8_t reg, const std::uint8_t * data, std::size_t length);
  bool readRegister(std::uint8_t reg, std::uint8_t * data, std::size_t length);
  void setError(const std::string & message);

  std::string device_;
  std::uint8_t address_;
  int fd_{-1};
  mutable std::mutex mutex_;
  std::string last_error_;
};

}  // namespace raspbot_v2
