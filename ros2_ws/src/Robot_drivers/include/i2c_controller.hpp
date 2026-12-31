#pragma once

#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>


/**
  * Low-level Linux i2c-dev interface for the robot's coprocessor.
  *
  * The device address (0x2B) identifies the coprocessor on the I2C bus.
  * The first byte of each register transaction identifies a register inside it.
  */
class I2CController
{
public:
    static constexpr std::uint8_t kDefaultDeviceAddress = 0x2B;
    static constexpr const char * kDefaultDevicePath = "/dev/i2c-1";

    explicit I2CController(const std::string & device_path = kDefaultDevicePath, std::uint8_t device_address = kDefaultDeviceAddress);

    ~I2CController();

    I2CController(const I2CController &) = delete;
    I2CController & operator=(const I2CController &) = delete;
    I2CController(I2CController &&) = delete;
    I2CController & operator=(I2CController &&) = delete;

    /** Write one register followed by its payload bytes. */
    void writeRegister(std::uint8_t reg, const std::vector<std::uint8_t> & data);

    /** Convenience overload for a single data byte. */
    void writeRegister(std::uint8_t reg, std::uint8_t value);

    /** Read length bytes from a register using a combined I2C transaction. */
    std::vector<std::uint8_t> readRegister(std::uint8_t reg, std::size_t length);

    /** Read a single byte from a register. */
    std::uint8_t readRegisterByte(std::uint8_t reg);

    [[nodiscard]] const std::string & devicePath() const noexcept;
    [[nodiscard]] std::uint8_t deviceAddress() const noexcept;

private:
    int fd_{-1};
    std::string device_path_;
    std::uint8_t device_address_;
    std::mutex mutex_;
};

extern I2CController GLOBALI2C_Controller;