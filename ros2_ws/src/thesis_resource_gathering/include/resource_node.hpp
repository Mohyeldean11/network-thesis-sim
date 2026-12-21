#ifndef RESOURCE_NODE_HPP_
#define RESOURCE_NODE_HPP_

#include "resource_gathering.hpp"

#include "rclcpp/rclcpp.hpp"
#include "thesis_interfaces/msg/resource_snapshot.hpp"
#include "thesis_interfaces/srv/get_resource_snapshot.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <functional>


class ResourceGatheringNode : public rclcpp::Node
{
public:
    ResourceGatheringNode();
private:
    void handleRequest(const std::shared_ptr<thesis_interfaces::srv::GetResourceSnapshot::Request> request, std::shared_ptr<thesis_interfaces::srv::GetResourceSnapshot::Response> response);

    std::unique_ptr<ResourceGathering> resource_gatherer_;

    rclcpp::Service<thesis_interfaces::srv::GetResourceSnapshot>::SharedPtr service_;

    std::uint32_t sequence_number_{0};
};

#endif