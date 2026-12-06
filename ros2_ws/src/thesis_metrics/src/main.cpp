#include "rclcpp/rclcpp.hpp"
#include "metrics_node.hpp"

#include <memory>

int main(int argc , char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<MetricsNode>();
    rclcpp::spin(node);
    node.reset();
    rclcpp::shutdown();
    return 0;
}
