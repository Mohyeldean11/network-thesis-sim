#ifndef RESOURCE_GATHERING_HPP_
#define RESOURCE_GATHERING_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

struct ResourceData
{
    // Identification
    std::string host_id;
    std::chrono::system_clock::time_point timestamp;

    // Static hardware profile
    std::string cpu_model;
    unsigned int cpu_cores{0};
    std::optional<double> cpu_max_frequency_mhz;
    std::optional<std::uint64_t> ram_total_bytes;

    // Dynamic computational resources
    std::optional<double> cpu_load_percent;
    std::optional<double> ram_usage_percent;
    std::optional<std::uint64_t> ram_used_bytes;
    std::optional<double> temperature_celsius;
    std::optional<std::uint64_t> ram_available_bytes;

    // Dynamic network resources
    std::optional<double> network_latency_ms;
    std::optional<double> network_packet_loss_percent;
    std::optional<bool> network_available;
};

struct ResourceGatheringConfig
{
    std::string host_id{"RPI5"};
    std::string network_target{"192.168.0.3"};
    int ping_count{1};
};

struct network_data
{
    std::optional<double> latency_ms;
    std::optional<double> packet_loss_percent;
    std::optional<bool> available;
    std::chrono::steady_clock::time_point last_update{};
    bool measurement_valid{false};
};

class ResourceGathering
{
private:
    ResourceGatheringConfig config_;

    // Latest network result shared between the monitor and snapshot caller.
    network_data shared_network_data_{};
    std::mutex network_mutex_;

    // Controls the monitor thread and allows prompt interruption of its wait.
    std::atomic<bool> keep_running_{true};
    std::mutex wait_mutex_;
    std::condition_variable wait_condition_;
    std::thread worker_thread_;

    // Internal CPU sampling state. These counters are not exposed in ResourceData.
    std::uint64_t previous_total_cpu_time_{0};
    std::uint64_t previous_idle_cpu_time_{0};
    bool cpu_baseline_initialized_{false};

    // Hardware profile
    std::string collectCPUModel();
    unsigned int collectLogicalCPUCount();
    std::optional<double> collectCPUMaxFrequency();

    // Dynamic resource collection
    std::optional<double> collectTemperature();
    std::optional<double> collectCPULoad();
    std::optional<double> collectRAMUsage(ResourceData &resource_data);

    // Runs continuously in the background; never called by collectSnapshot().
    void collectNetworkMetrics();

public:
    explicit ResourceGathering(const ResourceGatheringConfig &config = {});
    ~ResourceGathering();

    ResourceGathering(const ResourceGathering &) = delete;
    ResourceGathering &operator=(const ResourceGathering &) = delete;

    ResourceData collectSnapshot();
};

#endif  // RESOURCE_GATHERING_UPGRADE_HPP_