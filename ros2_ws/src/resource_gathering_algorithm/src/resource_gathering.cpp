#include "./../include/resource_gathering.hpp"

#include <cctype>
#include <chrono>
#include <condition_variable>
#include <exception>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>

namespace
{

// Restrict the configured destination to hostname/IP characters before placing
// it in a shell command. This prevents shell metacharacters and option injection.
bool isSafeNetworkTarget(const std::string &target)
{
    if (target.empty() || target.size() > 253)
    {
        return false;
    }

    if (!std::isalnum(static_cast<unsigned char>(target.front())))
    {
        return false;
    }

    for (const unsigned char character : target)
    {
        if (!std::isalnum(character) &&
            character != '.' &&
            character != '-' &&
            character != ':')
        {
            return false;
        }
    }

    return true;
}

std::optional<double> parsePacketLossPercent(const std::string &output)
{
    const std::string marker = "% packet loss";
    const std::size_t marker_position = output.find(marker);

    if (marker_position == std::string::npos || marker_position == 0)
    {
        return std::nullopt;
    }

    const std::size_t number_end = marker_position;
    const std::size_t number_start =
        output.find_last_not_of("0123456789.", number_end - 1);

    const std::size_t first_digit =
        (number_start == std::string::npos) ? 0 : number_start + 1;

    if (first_digit >= number_end)
    {
        return std::nullopt;
    }

    try
    {
        const double loss = std::stod(
            output.substr(first_digit, number_end - first_digit));

        if (loss < 0.0 || loss > 100.0)
        {
            return std::nullopt;
        }

        return loss;
    }
    catch (const std::exception &)
    {
        return std::nullopt;
    }
}

std::optional<double> parseAverageLatencyMs(const std::string &output)
{
    // iputils commonly prints either "rtt ..." or "round-trip ...".
    const std::size_t stats_position = output.find("min/avg/max");

    if (stats_position == std::string::npos)
    {
        return std::nullopt;
    }

    const std::size_t equals_position = output.find('=', stats_position);
    if (equals_position == std::string::npos)
    {
        return std::nullopt;
    }

    const std::size_t first_slash = output.find('/', equals_position + 1);
    if (first_slash == std::string::npos)
    {
        return std::nullopt;
    }

    const std::size_t second_slash = output.find('/', first_slash + 1);
    if (second_slash == std::string::npos)
    {
        return std::nullopt;
    }

    try
    {
        const double latency = std::stod(
            output.substr(first_slash + 1, second_slash - first_slash - 1));

        if (latency < 0.0)
        {
            return std::nullopt;
        }

        return latency;
    }
    catch (const std::exception &)
    {
        return std::nullopt;
    }
}

std::optional<bool> parseNetworkAvailability(const std::string &output)
{
    // Parse the received-packet count from the ping summary. The exact wording
    // differs slightly between iputils versions, so locate "received" first.
    const std::size_t received_position = output.find("received");
    if (received_position == std::string::npos)
    {
        return std::nullopt;
    }

    const std::size_t received_start =
        output.find_last_not_of(" \t", received_position - 1);

    if (received_start == std::string::npos)
    {
        return std::nullopt;
    }

    const std::size_t digits_start =
        output.find_last_not_of("0123456789", received_start);

    const std::size_t first_digit =
        (digits_start == std::string::npos) ? 0 : digits_start + 1;

    if (first_digit > received_start)
    {
        return std::nullopt;
    }

    try
    {
        const unsigned long received_count = std::stoul(
            output.substr(first_digit, received_start - first_digit + 1));

        return received_count > 0;
    }
    catch (const std::exception &)
    {
        return std::nullopt;
    }
}

}  // namespace

ResourceGathering::ResourceGathering(const ResourceGatheringConfig &config)
: config_(config)
{
    // Start network monitoring independently of snapshot requests.
    worker_thread_ = std::thread(
        &ResourceGathering::collectNetworkMetrics,
        this);
}

ResourceGathering::~ResourceGathering()
{
    keep_running_.store(false);
    wait_condition_.notify_all();

    if (worker_thread_.joinable())
    {
        worker_thread_.join();
    }
}

std::string ResourceGathering::collectCPUModel()
{
    std::ifstream cpu_info("/proc/cpuinfo");
    if (!cpu_info.is_open())
    {
        return "Unknown";
    }

    std::string line;

    while (std::getline(cpu_info, line))
    {
        if (line.rfind("model name", 0) == 0 ||
            line.rfind("Model", 0) == 0 ||
            line.rfind("Hardware", 0) == 0)
        {
            const std::size_t colon_position = line.find(':');

            if (colon_position == std::string::npos)
            {
                continue;
            }

            const std::size_t value_start = line.find_first_not_of(" \t", colon_position + 1);

            return (value_start == std::string::npos) ? "Unknown" : line.substr(value_start);
        }
    }

    return "Unknown";
}

unsigned int ResourceGathering::collectLogicalCPUCount()
{
    return std::thread::hardware_concurrency();
}

std::optional<double> ResourceGathering::collectCPUMaxFrequency()
{
    std::ifstream cpu_frequency(
        "/sys/devices/system/cpu/cpu0/cpufreq/cpuinfo_max_freq");

    if (!cpu_frequency.is_open())
    {
        return std::nullopt;
    }

    std::uint64_t frequency_khz{0};

    if (!(cpu_frequency >> frequency_khz) || frequency_khz == 0)
    {
        return std::nullopt;
    }

    // Linux cpufreq reports this value in kHz; ResourceData stores MHz.
    return static_cast<double>(frequency_khz) / 1000.0;
}

std::optional<double> ResourceGathering::collectTemperature()
{
    std::ifstream temperature_file("/sys/class/thermal/thermal_zone0/temp");

    if (!temperature_file.is_open())
    {
        return std::nullopt;
    }

    long temperature_millidegrees{0};

    if (!(temperature_file >> temperature_millidegrees))
    {
        return std::nullopt;
    }

    return static_cast<double>(temperature_millidegrees) / 1000.0;
}

std::optional<double> ResourceGathering::collectCPULoad()
{
    std::ifstream cpu_stat("/proc/stat");

    if (!cpu_stat.is_open())
    {
        return std::nullopt;
    }

    std::string cpu_label;
    std::uint64_t user{0};
    std::uint64_t nice{0};
    std::uint64_t system{0};
    std::uint64_t idle{0};
    std::uint64_t iowait{0};
    std::uint64_t irq{0};
    std::uint64_t softirq{0};
    std::uint64_t steal{0};

    if (!(cpu_stat >> cpu_label
                   >> user
                   >> nice
                   >> system
                   >> idle
                   >> iowait
                   >> irq
                   >> softirq
                   >> steal))
    {
        return std::nullopt;
    }

    if (cpu_label != "cpu")
    {
        return std::nullopt;
    }

    const std::uint64_t idle_time = idle + iowait;
    const std::uint64_t total_time =
        user + nice + system + idle + iowait + irq + softirq + steal;

    // The first sample establishes a baseline; a second sample is needed
    // before CPU utilization can be calculated.
    if (!cpu_baseline_initialized_)
    {
        previous_total_cpu_time_ = total_time;
        previous_idle_cpu_time_ = idle_time;
        cpu_baseline_initialized_ = true;
        return std::nullopt;
    }

    if (total_time <= previous_total_cpu_time_ ||
        idle_time < previous_idle_cpu_time_)
    {
        previous_total_cpu_time_ = total_time;
        previous_idle_cpu_time_ = idle_time;
        return std::nullopt;
    }

    const std::uint64_t total_delta = total_time - previous_total_cpu_time_;
    const std::uint64_t idle_delta = idle_time - previous_idle_cpu_time_;

    previous_total_cpu_time_ = total_time;
    previous_idle_cpu_time_ = idle_time;

    if (total_delta == 0 || idle_delta > total_delta)
    {
        return std::nullopt;
    }

    const double busy_delta = static_cast<double>(total_delta - idle_delta);

    return (busy_delta / static_cast<double>(total_delta)) * 100.0;
}

std::optional<double> ResourceGathering::collectRAMUsage(ResourceData &resource_data)
{
    std::ifstream meminfo("/proc/meminfo");

    if (!meminfo.is_open())
    {
        return std::nullopt;
    }

    std::string line;
    std::uint64_t total_kb{0};
    std::uint64_t available_kb{0};

    while (std::getline(meminfo, line))
    {
        std::istringstream line_stream(line);
        std::string key;
        std::uint64_t value{0};
        std::string unit;

        if (!(line_stream >> key >> value >> unit))
        {
            continue;
        }

        if (key == "MemTotal:")
        {
            total_kb = value;
        }
        else if (key == "MemAvailable:")
        {
            available_kb = value;
        }

        if (total_kb > 0 && available_kb > 0)
        {
            break;
        }
    }

    if (total_kb == 0 || available_kb > total_kb)
    {
        return std::nullopt;
    }

    const std::uint64_t total_bytes = total_kb * 1024ULL;
    const std::uint64_t used_bytes =(total_kb - available_kb) * 1024ULL;

    resource_data.ram_total_bytes = total_bytes;
    resource_data.ram_used_bytes = used_bytes;

    return (static_cast<double>(used_bytes) / static_cast<double>(total_bytes)) * 100.0;
}

// Continuously probe the Edge PC in the background. The target interval is
// 300 ms between probe starts; a probe is never overlapped with another probe.
void ResourceGathering::collectNetworkMetrics()
{
    if (!isSafeNetworkTarget(config_.network_target) || config_.ping_count <= 0)
    {
        // Publish an invalid measurement so snapshots do not mistake missing
        // monitoring data for a reachable Edge PC.
        std::lock_guard<std::mutex> lock(network_mutex_);
        shared_network_data_ = network_data{};
        return;
    }

    // The configured ping count defaults to one. A one-second per-reply timeout
    // bounds how long a failed probe can delay the next probe and shutdown.
    const std::string command =
        "ping -n -c " + std::to_string(config_.ping_count) +
        " -W 1 " + config_.network_target + " 2>&1";

    constexpr auto probe_interval = std::chrono::milliseconds(300);
    auto next_probe_time = std::chrono::steady_clock::now();

    while (keep_running_.load())
    {
        const auto probe_start = std::chrono::steady_clock::now();
        FILE *pipe = popen(command.c_str(), "r");

        network_data fresh_data{};
        std::string output;

        if (pipe != nullptr)
        {
            char buffer[256];
            while (fgets(buffer, sizeof(buffer), pipe) != nullptr)
            {
                output += buffer;
            }
            (void)pclose(pipe);

            fresh_data.packet_loss_percent = parsePacketLossPercent(output);
            fresh_data.available = parseNetworkAvailability(output);

            if (fresh_data.available.has_value() && fresh_data.available.value())
            {
                fresh_data.latency_ms = parseAverageLatencyMs(output);
            }

            fresh_data.measurement_valid =
                fresh_data.packet_loss_percent.has_value() &&
                fresh_data.available.has_value();
        }

        // Timestamp every completed attempt, including a failed/unparseable
        // attempt. measurement_valid distinguishes valid results from errors.
        fresh_data.last_update = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> lock(network_mutex_);
            shared_network_data_ = fresh_data;
        }

        // Keep a 300 ms target interval between probe starts. If ping itself
        // takes longer, immediately begin the next iteration after it finishes.
        next_probe_time = probe_start + probe_interval;
        std::unique_lock<std::mutex> wait_lock(wait_mutex_);
        wait_condition_.wait_until(
            wait_lock,
            next_probe_time,
            [this]() { return !keep_running_.load(); });
    }
}

ResourceData ResourceGathering::collectSnapshot()
{
    ResourceData data{};

    // Identification
    data.host_id = config_.host_id;
    data.timestamp = std::chrono::system_clock::now();

    // Hardware profile
    data.cpu_model = collectCPUModel();
    data.cpu_cores = collectLogicalCPUCount();
    data.cpu_max_frequency_mhz = collectCPUMaxFrequency();

    // Dynamic computational resources
    data.cpu_load_percent = collectCPULoad();
    data.temperature_celsius = collectTemperature();
    data.ram_usage_percent = collectRAMUsage(data);

    // Copy the most recent background network measurement. No ping process is
    // started here, so snapshot collection does not wait for network probing.
    network_data latest_network_data;
    {
        std::lock_guard<std::mutex> lock(network_mutex_);
        latest_network_data = shared_network_data_;
    }

    // Reject stale measurements. A stopped or delayed monitor must not make an
    // old successful ping look like the Edge PC is still reachable.
    constexpr auto network_freshness_limit = std::chrono::milliseconds(1500);
    const auto now = std::chrono::steady_clock::now();
    const bool network_data_is_fresh =
        latest_network_data.measurement_valid &&
        latest_network_data.last_update.time_since_epoch().count() != 0 &&
        now - latest_network_data.last_update <= network_freshness_limit;

    if (network_data_is_fresh)
    {
        data.network_latency_ms = latest_network_data.latency_ms;
        data.network_packet_loss_percent = latest_network_data.packet_loss_percent;
        data.network_available = latest_network_data.available;
    }
    
    if(data.ram_total_bytes.has_value() && data.ram_used_bytes.has_value())
    {
        data.ram_available_bytes =  *data.ram_total_bytes - *data.ram_used_bytes;
    }

    return data;
}


// ResourceData::operator-()
// {
//     return (this->ram_total_bytes - this->ram_used_bytes) ;
// }