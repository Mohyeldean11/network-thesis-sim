#include "raspbot_v2/raspbot_driver.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <ctime>
#include <functional>
#include <stdexcept>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

namespace
{
using SteadyClock = std::chrono::steady_clock;

enum class MissionState
{
  WAIT_FOR_START_A,
  DRIVE_TO_B,
  WAIT_FOR_INFORMATION,
  ROTATE_AT_B,
  DRIVE_TO_A,
  COMPLETE,
  FAULT
};

const char * stateName(const MissionState state)
{
  switch (state) {
    case MissionState::WAIT_FOR_START_A: return "WAIT_FOR_START_A";
    case MissionState::DRIVE_TO_B: return "DRIVE_TO_B";
    case MissionState::WAIT_FOR_INFORMATION: return "WAIT_FOR_INFORMATION";
    case MissionState::ROTATE_AT_B: return "ROTATE_AT_B";
    case MissionState::DRIVE_TO_A: return "DRIVE_TO_A";
    case MissionState::COMPLETE: return "COMPLETE";
    case MissionState::FAULT: return "FAULT";
  }
  return "UNKNOWN";
}

std::string csvEscape(const std::string & input)
{
  std::string output = "\"";
  for (const char character : input) {
    if (character == '"') {
      output += "\"\"";
    } else {
      output += character;
    }
  }
  output += '"';
  return output;
}

std::string isoTimestamp()
{
  const auto now = std::chrono::system_clock::now();
  const std::time_t time = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
  gmtime_r(&time, &tm);
  std::ostringstream stream;
  stream << std::put_time(&tm, "%Y-%m-%dT%H:%M:%SZ");
  return stream.str();
}

struct MotionPattern
{
  std::array<std::uint8_t, 4> directions{};
  std::array<std::uint8_t, 4> speeds{};
};

}  // namespace

class MissionControllerNode final : public rclcpp::Node
{
public:
  MissionControllerNode()
  : Node("raspbot_mission_controller")
  {
    const auto i2c_device = declare_parameter<std::string>("i2c_device", "/dev/i2c-1");
    const auto i2c_address = declare_parameter<int>("i2c_address", 0x2B);
    marker_topic_ = declare_parameter<std::string>("marker_topic", "/perception/recognized_marker");
    information_topic_ = declare_parameter<std::string>(
      "information_topic", "/perception/extracted_information");
    state_topic_ = declare_parameter<std::string>("state_topic", "/mission/state");
    result_topic_ = declare_parameter<std::string>("result_topic", "/mission/result");
    result_file_ = declare_parameter<std::string>(
      "result_file", "raspbot_mission_results.csv");
    movement_enabled_ = declare_parameter<bool>("movement_enabled", false);
    drive_timeout_sec_ = declare_parameter<double>("drive_timeout_sec", 45.0);
    information_timeout_sec_ = declare_parameter<double>("information_timeout_sec", 20.0);
    rotation_duration_ms_ = declare_parameter<int>("rotation_duration_ms", 1500);

    to_b_ = readPattern("to_b");
    rotate_ = readPattern("rotate_at_b");
    to_a_ = readPattern("to_a");

    if (i2c_address < 0 || i2c_address > 0x7F) {
      throw std::invalid_argument("i2c_address must be a 7-bit I2C address");
    }
    if (drive_timeout_sec_ <= 0.0 || information_timeout_sec_ <= 0.0 ||
      rotation_duration_ms_ <= 0)
    {
      throw std::invalid_argument("Timeouts and rotation_duration_ms must be positive");
    }

    driver_ = std::make_unique<raspbot_v2::RaspbotDriver>(
      i2c_device, static_cast<std::uint8_t>(i2c_address));

    state_pub_ = create_publisher<std_msgs::msg::String>(state_topic_, 10);
    result_pub_ = create_publisher<std_msgs::msg::String>(result_topic_, 10);
    marker_sub_ = create_subscription<std_msgs::msg::String>(
      marker_topic_, rclcpp::QoS(10),
      std::bind(&MissionControllerNode::onMarker, this, std::placeholders::_1));
    information_sub_ = create_subscription<std_msgs::msg::String>(
      information_topic_, rclcpp::QoS(10),
      std::bind(&MissionControllerNode::onInformation, this, std::placeholders::_1));

    if (!driver_->open()) {
      enterFault("Could not open Raspbot I2C interface: " + driver_->lastError());
    } else {
      RCLCPP_INFO(get_logger(), "Opened Raspbot I2C device %s at address 0x%02X",
        i2c_device.c_str(), i2c_address);
      if (!movement_enabled_) {
        RCLCPP_WARN(get_logger(),
          "movement_enabled=false: mission will not move the robot. Configure and bench-test motion first.");
      }
      publishState();
    }

    timer_ = create_wall_timer(
      std::chrono::milliseconds(50), std::bind(&MissionControllerNode::onTimer, this));
  }

  ~MissionControllerNode() override
  {
    if (driver_ && driver_->isOpen()) {
      (void)driver_->stopAllMotors();
    }
  }

private:
  MotionPattern readPattern(const std::string & prefix)
  {
    const auto directions = declare_parameter<std::vector<std::int64_t>>(
      prefix + ".directions", std::vector<std::int64_t>{0, 0, 0, 0});
    const auto speeds = declare_parameter<std::vector<std::int64_t>>(
      prefix + ".speeds", std::vector<std::int64_t>{0, 0, 0, 0});
    if (directions.size() != 4U || speeds.size() != 4U) {
      throw std::invalid_argument(prefix + " directions and speeds must each contain four values");
    }

    MotionPattern pattern;
    for (std::size_t index = 0; index < 4U; ++index) {
      if (directions[index] < 0 || directions[index] > 1 ||
        speeds[index] < 0 || speeds[index] > 255)
      {
        throw std::invalid_argument(prefix + " values out of range (direction 0..1, speed 0..255)");
      }
      pattern.directions[index] = static_cast<std::uint8_t>(directions[index]);
      pattern.speeds[index] = static_cast<std::uint8_t>(speeds[index]);
    }
    return pattern;
  }

  bool applyPattern(const MotionPattern & pattern)
  {
    bool success = true;
    // The protocol says each motor is addressed individually. The exact
    // Mecanum direction/sign combination must be calibrated on this robot.
    for (std::uint8_t motor = 0; motor < 4U; ++motor) {
      if (!driver_->setMotor(motor, pattern.directions[motor], pattern.speeds[motor])) {
        success = false;
        RCLCPP_ERROR(get_logger(), "Motor %u command failed: %s",
          motor, driver_->lastError().c_str());
      }
    }
    if (!success) {
      (void)driver_->stopAllMotors();
    }
    return success;
  }

  void stopMotors()
  {
    if (!driver_->stopAllMotors()) {
      enterFault("Failed to send stop command to all motors: " + driver_->lastError());
    }
  }

  void publishState()
  {
    std_msgs::msg::String message;
    message.data = stateName(state_);
    state_pub_->publish(message);
    RCLCPP_INFO(get_logger(), "Mission state: %s", message.data.c_str());
  }

  void publishResult(const std::string & text)
  {
    std_msgs::msg::String message;
    message.data = text;
    result_pub_->publish(message);
  }

  void enterFault(const std::string & reason)
  {
    if (state_ == MissionState::FAULT) {
      return;
    }
    if (driver_ && driver_->isOpen()) {
      (void)driver_->stopAllMotors();
    }
    state_ = MissionState::FAULT;
    publishState();
    RCLCPP_FATAL(get_logger(), "Mission fault: %s", reason.c_str());
    publishResult("FAULT: " + reason);
  }

  bool beginDrive(const MotionPattern & pattern, const MissionState new_state)
  {
    if (!movement_enabled_) {
      RCLCPP_ERROR(get_logger(), "Movement requested but movement_enabled is false");
      return false;
    }
    if (!applyPattern(pattern)) {
      enterFault("Failed to apply motor pattern");
      return false;
    }
    state_ = new_state;
    state_started_ = SteadyClock::now();
    publishState();
    return true;
  }

  void onMarker(const std_msgs::msg::String::SharedPtr message)
  {
    if (state_ == MissionState::FAULT || state_ == MissionState::COMPLETE) {
      return;
    }
    const std::string marker = message->data;

    if (state_ == MissionState::WAIT_FOR_START_A && marker == "A") {
      if (!movement_enabled_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
          "Detected A, but movement_enabled=false; no motor commands sent");
        return;
      }
      RCLCPP_INFO(get_logger(), "Start marker A recognized; driving toward B");
      (void)beginDrive(to_b_, MissionState::DRIVE_TO_B);
    } else if (state_ == MissionState::DRIVE_TO_B && marker == "B") {
      stopMotors();
      if (state_ == MissionState::FAULT) {
        return;
      }
      state_ = MissionState::WAIT_FOR_INFORMATION;
      state_started_ = SteadyClock::now();
      publishState();
      RCLCPP_INFO(get_logger(), "Marker B recognized; robot stopped, waiting for extracted information");
    } else if (state_ == MissionState::DRIVE_TO_A && marker == "A") {
      stopMotors();
      if (state_ == MissionState::FAULT) {
        return;
      }
      state_ = MissionState::COMPLETE;
      publishState();
      publishResult("MISSION_COMPLETE");
      RCLCPP_INFO(get_logger(), "Marker A recognized; mission complete");
    }
  }

  void onInformation(const std_msgs::msg::String::SharedPtr message)
  {
    if (state_ != MissionState::WAIT_FOR_INFORMATION || message->data.empty()) {
      return;
    }
    if (!appendResult(message->data)) {
      enterFault("Could not write extracted information to " + result_file_);
      return;
    }
    RCLCPP_INFO(get_logger(), "Information saved to %s", result_file_.c_str());

    if (!beginDrive(rotate_, MissionState::ROTATE_AT_B)) {
      if (state_ != MissionState::FAULT) {
        enterFault("Could not start configured rotation pattern");
      }
      return;
    }
    state_started_ = SteadyClock::now();
  }

  bool appendResult(const std::string & information)
  {
    try {
      const std::filesystem::path path(result_file_);
      if (path.has_parent_path()) {
        std::filesystem::create_directories(path.parent_path());
      }
      const bool needs_header = !std::filesystem::exists(path) ||
        std::filesystem::file_size(path) == 0U;
      std::ofstream output(path, std::ios::app);
      if (!output) {
        return false;
      }
      if (needs_header) {
        output << "timestamp_utc,location,information\n";
      }
      output << csvEscape(isoTimestamp()) << ",\"B\"," << csvEscape(information) << '\n';
      output.flush();
      return output.good();
    } catch (const std::exception & exception) {
      RCLCPP_ERROR(get_logger(), "Result file error: %s", exception.what());
      return false;
    }
  }

  void onTimer()
  {
    if (state_ == MissionState::FAULT || state_ == MissionState::COMPLETE ||
      state_ == MissionState::WAIT_FOR_START_A)
    {
      return;
    }

    const auto elapsed = std::chrono::duration<double>(SteadyClock::now() - state_started_).count();
    if ((state_ == MissionState::DRIVE_TO_B || state_ == MissionState::DRIVE_TO_A) &&
      elapsed > drive_timeout_sec_)
    {
      enterFault("Drive timeout: expected visual destination marker was not detected");
    } else if (state_ == MissionState::WAIT_FOR_INFORMATION &&
      elapsed > information_timeout_sec_)
    {
      enterFault("Timed out waiting for extracted information at B");
    } else if (state_ == MissionState::ROTATE_AT_B &&
      elapsed * 1000.0 >= static_cast<double>(rotation_duration_ms_))
    {
      stopMotors();
      if (state_ != MissionState::FAULT) {
        RCLCPP_INFO(get_logger(), "Rotation interval complete; returning toward A");
        (void)beginDrive(to_a_, MissionState::DRIVE_TO_A);
      }
    }
  }

  std::unique_ptr<raspbot_v2::RaspbotDriver> driver_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr marker_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr information_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr result_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  std::string marker_topic_;
  std::string information_topic_;
  std::string state_topic_;
  std::string result_topic_;
  std::string result_file_;
  bool movement_enabled_{false};
  double drive_timeout_sec_{45.0};
  double information_timeout_sec_{20.0};
  int rotation_duration_ms_{1500};
  MotionPattern to_b_;
  MotionPattern rotate_;
  MotionPattern to_a_;
  MissionState state_{MissionState::WAIT_FOR_START_A};
  SteadyClock::time_point state_started_{SteadyClock::now()};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<MissionControllerNode>());
  } catch (const std::exception & exception) {
    RCLCPP_FATAL(rclcpp::get_logger("raspbot_mission_controller"),
      "Fatal initialization error: %s", exception.what());
  }
  rclcpp::shutdown();
  return 0;
}
