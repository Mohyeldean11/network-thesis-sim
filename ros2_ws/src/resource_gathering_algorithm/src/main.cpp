#include "./../include/resource_gathering.hpp"

#include <chrono>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <optional>
#include <string>
#include <thread>

namespace
{

template <typename T>
void printOpt(const std::string &label, const std::optional<T> &value, const std::string &unit = "")
{
    std::cout << "  " << std::left << std::setw(24) << label << ": ";
    if (value.has_value())
    {
        std::cout << *value << unit << "\n";
    }
    else
    {
        std::cout << "N/A\n";
    }
}

void printBool(const std::string &label, const std::optional<bool> &value)
{
    std::cout << "  " << std::left << std::setw(24) << label << ": ";
    if (value.has_value())
    {
        std::cout << (*value ? "yes" : "no") << "\n";
    }
    else
    {
        std::cout << "N/A\n";
    }
}

void printSnapshot(int index, const ResourceData &d)
{
    const std::time_t t = std::chrono::system_clock::to_time_t(d.timestamp);

    std::cout << "\n=== Snapshot " << index << " ===\n";
    std::cout << std::fixed << std::setprecision(2);
    std::cout << "  " << std::left << std::setw(24) << "host_id" << ": " << d.host_id << "\n";
    std::cout << "  " << std::left << std::setw(24) << "timestamp" << ": "
              << std::put_time(std::localtime(&t), "%Y-%m-%d %H:%M:%S") << "\n";

    std::cout << "-- Hardware --\n";
    std::cout << "  " << std::left << std::setw(24) << "cpu_model" << ": " << d.cpu_model << "\n";
    std::cout << "  " << std::left << std::setw(24) << "cpu_cores" << ": " << d.cpu_cores << "\n";
    printOpt("cpu_max_frequency", d.cpu_max_frequency_mhz, " MHz");
    printOpt("ram_total", d.ram_total_bytes, " bytes");

    std::cout << "-- Computational --\n";
    printOpt("cpu_load", d.cpu_load_percent, " %");
    printOpt("ram_usage", d.ram_usage_percent, " %");
    printOpt("ram_used", d.ram_used_bytes, " bytes");
    printOpt("ram_available", d.ram_available_bytes, " bytes");
    printOpt("temperature", d.temperature_celsius, " C");

    std::cout << "-- Network --\n";
    printOpt("latency", d.network_latency_ms, " ms");
    printOpt("packet_loss", d.network_packet_loss_percent, " %");
    printBool("network_available", d.network_available);
}

}  // namespace

int main(int argc, char *argv[])
{
    ResourceGatheringConfig config;
    if(argc > 1 )
    {
        config.network_target = argv[1];
    }

    std::cout << "Host: " << config.host_id << " | Pinging target: " << config.network_target << " | count: " << config.ping_count << "\n";

    ResourceGathering gatherer(config);

    constexpr int kSnapshots = 3;

    for (int i = 1; i <= kSnapshots; ++i)
    {
        const ResourceData data = gatherer.collectSnapshot();
        printSnapshot(i, data);

        if (i == 1)
        {
            std::cout << "\n(note: cpu_load is N/A on the first snapshot, it only sets the baseline)\n";
        }

        if (i < kSnapshots)
        {
            std::this_thread::sleep_for(std::chrono::seconds(1));
        }
    }

    // Negative test: unsafe target must be rejected -> network metrics N/A
    std::cout << "\n=== Unsafe target test ===\n";
    ResourceGatheringConfig bad_config = config;
    bad_config.network_target = "8.8.8.8; echo pwned";
    ResourceGathering bad_gatherer(bad_config);
    const ResourceData bad = bad_gatherer.collectSnapshot();
    printOpt("latency", bad.network_latency_ms, " ms");
    printOpt("packet_loss", bad.network_packet_loss_percent, " %");
    printBool("network_available", bad.network_available);

    return 0;
}