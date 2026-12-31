#include "./../include/i2c_controller.hpp"

#include <cerrno>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <system_error>

#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>

I2CController GLOBALI2C_Controller;


I2CController::I2CController(const std::string & device_path, std::uint8_t device_address)
: device_path_(device_path), device_address_(device_address)
{
    if (device_address_ > 0x7F)
    {
        throw std::invalid_argument("I2C address must be a 7-bit address (0x00-0x7F)");
    }
    //opening linux system calls,.c_str() converts it to normal c style string
    fd_ = ::open(device_path_.c_str(), O_RDWR | O_CLOEXEC);
    if (fd_ < 0)
    {
        throw std::system_error(errno, std::generic_category(), "Failed to open " + device_path_);
    }

    if (::ioctl(fd_, I2C_SLAVE, static_cast<unsigned long>(device_address_)) < 0)
    {
        const int error = errno;
        ::close(fd_);
        fd_ = -1;

        throw std::system_error(error, std::generic_category(), "Failed to select I2C slave address");
    }
}

I2CController::~I2CController()
{
    if (fd_ >= 0) {
        ::close(fd_);
    }
}

void I2CController::writeRegister( std::uint8_t reg, const std::vector<std::uint8_t> & data)
{
    if (data.size() >= static_cast<std::size_t>(std::numeric_limits<decltype(i2c_msg::len)>::max()))
    {
        throw std::length_error("I2C write payload is too large");
    }

    std::vector<std::uint8_t> buffer;

    buffer.reserve(data.size() + 1);
    buffer.push_back(reg);
    buffer.insert(buffer.end(), data.begin(), data.end());

    std::lock_guard<std::mutex> lock(mutex_);
    const ssize_t written = ::write(fd_, buffer.data(), buffer.size());

    if (written < 0)
    {
        throw std::system_error(errno, std::generic_category(), "I2C register write failed");
    }
    if (static_cast<std::size_t>(written) != buffer.size())
    {
        throw std::runtime_error("I2C register write was incomplete");
    }
}

void I2CController::writeRegister(std::uint8_t reg, std::uint8_t value)
{
    writeRegister(reg, std::vector<std::uint8_t>{value});
}

std::vector<std::uint8_t> I2CController::readRegister(std::uint8_t reg, std::size_t length)
{
    if (length == 0)
    {
        throw std::invalid_argument("I2C read length must be greater than zero");
    }
    if (length > std::numeric_limits<decltype(i2c_msg::len)>::max())
    {
        throw std::length_error("I2C read length is too large");
    }

    std::vector<std::uint8_t> result(length, 0);

    std::uint8_t register_address = reg;

    i2c_msg messages[2]{};
    messages[0].addr = device_address_;
    messages[0].flags = 0;
    messages[0].len = 1;
    messages[0].buf = &register_address;

    messages[1].addr = device_address_;
    messages[1].flags = I2C_M_RD;
    messages[1].len = static_cast<decltype(i2c_msg::len)>(length);
    messages[1].buf = result.data();

    i2c_rdwr_ioctl_data transaction{};
    transaction.msgs = messages;
    transaction.nmsgs = 2;

    std::lock_guard<std::mutex> lock(mutex_);
  
    if (::ioctl(fd_, I2C_RDWR, &transaction) < 0)
    {
        throw std::system_error(errno, std::generic_category(), "I2C register read failed");
    }

    return result;
}

std::uint8_t I2CController::readRegisterByte(std::uint8_t reg)
{
    return readRegister(reg, 1).front();
}

const std::string & I2CController::devicePath() const noexcept
{
    return device_path_;
}

std::uint8_t I2CController::deviceAddress() const noexcept
{
    return device_address_;
}

