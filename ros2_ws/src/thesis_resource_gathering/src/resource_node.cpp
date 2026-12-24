#include "resource_node.hpp"

ResourceGatheringNode::ResourceGatheringNode(): Node("resource_gathering_node")
{
    // Configuration parameters
    const std::string host_id = this->declare_parameter<std::string>("host_id", "RPI5");

    const std::string network_target = this->declare_parameter<std::string>( "network_target", "192.168.0.3");

    const int ping_count = this->declare_parameter<int>("ping_count", 3);

    ResourceGatheringConfig config;
    config.host_id = host_id;
    config.network_target = network_target;
    config.ping_count = ping_count;
    resource_gatherer_ = std::make_unique<ResourceGathering>(config);
    
    service_ = 
    this->create_service<
    thesis_interfaces::srv::GetResourceSnapshot>
    (
        "/get_resource_snapshot",
        std::bind
        (
            &ResourceGatheringNode::handleRequest,
            this,
            std::placeholders::_1,
            std::placeholders::_2
        )
    );

    RCLCPP_INFO
    (
        this->get_logger(),
        "Resource gathering service ready. Host: %s, Edge: %s",
        host_id.c_str(),
        network_target.c_str()
    );

}

void ResourceGatheringNode::handleRequest(const std::shared_ptr<thesis_interfaces::srv::GetResourceSnapshot::Request> request, std::shared_ptr<thesis_interfaces::srv::GetResourceSnapshot::Response> response)
{
    //onrequest service
    (void)request;

    // Collect a fresh resource snapshot
    const ResourceData data = resource_gatherer_->collectSnapshot();
    auto &snapshot = response->snapshot;

    // Timestamp and identification
    snapshot.header.stamp = this->now();
    snapshot.header.frame_id = "robot";
    snapshot.sequence_number = sequence_number_++;

    // Robot computational resources
    snapshot.robot_cpu_usage = static_cast<float>(data.cpu_load_percent.value_or(0.0));
    snapshot.robot_ram_usage = static_cast<float>(data.ram_usage_percent.value_or(0.0));
    snapshot.robot_available_ram = data.ram_available_bytes.value_or(0);
    snapshot.robot_metrics_valid = data.cpu_load_percent.has_value() && data.ram_usage_percent.has_value() && data.ram_available_bytes.has_value();

    // Network resources: RPi -> Edge PC
    snapshot.network_rtt_ms =  static_cast<float>(data.network_latency_ms.value_or(0.0));
    snapshot.network_packet_loss = static_cast<float>( data.network_packet_loss_percent.value_or(100.0));
    snapshot.network_bandwidth_mbps = 0.0F;
    snapshot.network_metrics_valid = data.network_packet_loss_percent.has_value() && data.network_available.has_value();

    // Edge telemetry is not implemented yet
    snapshot.edge_cpu_usage = 0.0F;
    snapshot.edge_ram_usage = 0.0F;
    snapshot.edge_available_ram = 0;
    snapshot.edge_metrics_valid = false;
    snapshot.robot_available = true;
    snapshot.edge_available = data.network_available.value_or(false);

    RCLCPP_INFO
    (
        this->get_logger(),
        "Snapshot %u | CPU: %.2f%% | RAM: %.2f%% | RTT: %.2f ms | Edge: %s",
        snapshot.sequence_number,
        snapshot.robot_cpu_usage,
        snapshot.robot_ram_usage,
        snapshot.network_rtt_ms,
        snapshot.edge_available ? "available" : "unavailable"
    );
}


