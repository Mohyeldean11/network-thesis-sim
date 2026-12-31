#ifndef METRICS_CALC_ALGO_HPP
#define METRICS_CALC_ALGO_HPP
#include <cmath>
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
    TIMED_OUT,          // Request exceeded its deadline.
    INVALID             //iNVALID REQUEST
};

enum class DurationValidity
{
    UNAVAILABLE,
    VALID,
    INVALID_ORDER
};


// ROS-independent representation of an incoming measurement event.
// The ROS 2 message callback should convert its message into this structure.
struct MetricsEventData
{
    // Event identification and correlation.
    std::string event_id;
    std::string experiment_id;
    std::string request_id;
    std::uint64_t sequence_number{0};

    // Event origin and type.
    std::string source_node;
    std::string event_type;

    // Execution context.
    std::string execution_mode;
    std::string image_id;

    // Generic measurement payload (not consumed by the request lifecycle calculator yet however it can be handled by separate metric-specific logic).
    std::string metric_name;
    double metric_value{0.0};
    std::string unit;

    // Optional human-readable context.
    std::string description;

    // Timestamp in nanoseconds. All timestamps used for a duration must belong to a compatible clock domain.
    std::int64_t timestamp_ns{0};
    std::string metric_text;
};

// Consolidated lifecycle data and derived durations for one request.
struct RequestMetrics
{
    std::string request_id;
    std::string experiment_id;
    std::string execution_mode;

    std::int64_t request_start_ns{0};
    std::int64_t processing_start_ns{0};
    std::int64_t processing_finish_ns{0};
    std::int64_t request_finish_ns{0};

    std::optional<double> action_reported_processing_time_ms{std::nullopt};
    std::optional<double> image_conversion_time_ms{std::nullopt};
    std::optional<double> perception_total_execution_time_ms{std::nullopt};
    std::optional<double> lifecycle_processing_time_ms{std::nullopt};
    std::optional<double> end_to_end_time_ms{std::nullopt};

    // Explicit presence flags preserve timestamp zero as a valid value.
    bool has_request_start{false};
    bool has_processing_start{false};
    bool has_processing_finish{false};
    bool has_request_finish{false};


    DurationValidity processing_duration_validity{DurationValidity::UNAVAILABLE};
    DurationValidity end_to_end_duration_validity{DurationValidity::UNAVAILABLE};

    RequestStatus status{RequestStatus::NOT_STARTED};

};

class MetricsCalculator
{
private:
    // Average O(1) lookup by (experiment ID, request ID).
    std::unordered_map<std::string, RequestMetrics> request_data_;

    //creating a request key with experiment id and request id
    static std::string makeRequestKey(const std::string &experiment_id,const std::string &request_id);

public:
    MetricsCalculator() = default;
    ~MetricsCalculator() = default;

    // Returns true only when a recognized lifecycle transition was accepted.
    bool processEvent(const MetricsEventData &event);
    //checking the validity of the transition status
    bool isValidTransition(RequestStatus current ,RequestStatus next)const;

    // Returns a snapshot with durations calculated from available timestamps.
    RequestMetrics calculateRequestMetrics(const std::string &experiment_id,const std::string &request_id)const;
    
    //processing the next request status
    static RequestStatus ProcessRequestStatus(const std::string input_EventType);

    // Associates a perception measurement with an existing request.
    bool processMeasurement(const MetricsEventData & event);
};

#endif
