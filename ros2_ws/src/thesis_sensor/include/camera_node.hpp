#include <chrono>
#include <cstdint>
#include <cstddef>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>

#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

class CameraNode : public rclcpp::Node
{
public:
    CameraNode();
    ~CameraNode() override;

private:    
    void publish_image();
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    cv::VideoCapture camera_;
    
    int device_id_{0};
    int image_width_{640};
    int image_height_{480};
    int capture_interval_ms_{250};
};