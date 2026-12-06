#ifndef METRICS_CALC_ALGO_HPP
#define METRICS_CALC_ALGO_HPP

#include <cstdint>
#include <optional>
#include <string>
#include <unordered_map>

// Lifecycle state of one request.
enum class RequestStatus
{
    NOT_STARTED,      // No accepted lifecycle event has started the request.
    PENDING,           // Request created, processing not started.
    PROCESSING,        // Perception is running.
    AWAITING_RESULT,   // Processing finished; awaiting the request result.
    SUCCEEDED,         // Request completed successfully.
    FAILED,            // Request failed.
    TIMED_OUT          // Request exceeded its deadline.
};

enum class DurationValidity
{
    UNAVAILABLE,
    VALID,
    INVALID_ORDER
};


// ROS-independent representation of an incoming measurement event.
struct MetricsEventData
{
    // Event identification.
    std::string event_id;
    std::string experiment_id;
    std::string request_id;
    std::uint64_t sequence_number{0};
    // Event origin.
    std::string source_node;
    std::string event_type;

    // Execution context.
    std::string execution_mode;
    std::string image_id;

    // Measurement information.
    std::string metric_name;
    double metric_value{0.0};
    std::string unit;

    // Descriptive data.
    std::string description;

    // Event timestamp.
    std::int64_t timestamp_ns{0};
};

// Consolidated measurements for one request. Timestamp presence is explicit so
// simulation time zero remains valid and optional durations distinguish missing
// or invalid-order timestamps from a legitimate zero duration.
struct RequestMetrics
{
    std::string request_id;
    std::string experiment_id;
    std::string execution_mode;

    std::int64_t request_start_ns{0};
    std::int64_t processing_start_ns{0};
    std::int64_t processing_finish_ns{0};
    std::int64_t request_finish_ns{0};
    bool has_request_start{false};
    bool has_processing_start{false};
    bool has_processing_finish{false};
    bool has_request_finish{false};

    std::optional<double> processing_time_ms;
    std::optional<double> end_to_end_time_ms;
    DurationValidity processing_duration_validity{DurationValidity::UNAVAILABLE};
    DurationValidity end_to_end_duration_validity{DurationValidity::UNAVAILABLE};

    RequestStatus status{RequestStatus::NOT_STARTED};

};

class MetricsCalculator
{
private:
    // Average O(1) lookup by (experiment ID, request ID).
    std::unordered_map<std::string, RequestMetrics> request_data_;
    static std::string makeRequestKey(
        const std::string &experiment_id,
        const std::string &request_id);

public:
    MetricsCalculator() = default;
    ~MetricsCalculator() = default;

    // Returns true only when a recognized lifecycle transition was accepted.
    bool processEvent(const MetricsEventData &event);
    bool isValidTransition(RequestStatus current ,RequestStatus next)const;
    RequestMetrics calculateRequestMetrics(
        const std::string &experiment_id,
        const std::string &request_id)const;
};

#endif
