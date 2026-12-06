#include "metrics_node.hpp"

#include <chrono>
#include <cmath>
#include <ctime>
#include <exception>
#include <functional>
#include <iomanip>
#include <sstream>
#include <utility>

namespace
{
  constexpr std::size_t kEventQueueDepth = 1000;
  constexpr std::size_t kDeduplicationWindow = 10000;
  constexpr std::uint32_t kNanosecondsPerSecond = 1000000000U;

  std::string defaultRunId()
  {
    const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
    std::tm local_time{};
    localtime_r(&now, &local_time);
    std::ostringstream result;
    result << "run_" << std::put_time(&local_time, "%Y%m%d_%H%M%S");
    return result.str();
  }
}

MetricsNode::MetricsNode()
: Node("metrics_node")
{
  output_root_ = declare_parameter<std::string>("output_root", "experiments");
  const auto run_id = declare_parameter<std::string>("run_id", defaultRunId());
  csv_writer_ = std::make_unique<CsvWriter>(output_root_, run_id);

  // Reliable delivery suits experiment records; both middleware history and the local queue are bounded.
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(kEventQueueDepth)).reliable();
  subscription_ = create_subscription<thesis_interfaces::msg::MetricEvent>(
    "/metrics/events", qos,
    std::bind(&MetricsNode::eventCallback, this, std::placeholders::_1));
  writer_thread_ = std::thread(&MetricsNode::writerThreadEntry, this);
  RCLCPP_INFO(get_logger(), "Listening on /metrics/events; CSV root: %s", output_root_.c_str());
}

MetricsNode::~MetricsNode()
{
  subscription_.reset();
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    stopping_ = true;
  }
  queue_condition_.notify_one();
  if (writer_thread_.joinable()) {
    writer_thread_.join();
  }
  RCLCPP_INFO(get_logger(),
    "Metrics run summary: invalid_events=%llu invalid_measurements=%llu duplicates=%llu "
    "queue_overflows=%llu rejected_stopping=%llu missing_event_ids=%llu mode_conflicts=%llu "
    "persistence_failures=%llu writer_exceptions=%llu abandoned_queued_events=%llu",
    static_cast<unsigned long long>(invalid_events_.load()),
    static_cast<unsigned long long>(invalid_measurements_.load()),
    static_cast<unsigned long long>(duplicates_.load()),
    static_cast<unsigned long long>(queue_overflows_.load()),
    static_cast<unsigned long long>(rejected_stopping_.load()),
    static_cast<unsigned long long>(missing_event_ids_.load()),
    static_cast<unsigned long long>(mode_conflicts_.load()),
    static_cast<unsigned long long>(persistence_failures_.load()),
    static_cast<unsigned long long>(writer_exceptions_.load()),
    static_cast<unsigned long long>(abandoned_events_.load()));
}

MetricsEventData MetricsNode::convert(const thesis_interfaces::msg::MetricEvent &message)
{
  MetricsEventData event;
  event.event_id = message.event_id;
  event.experiment_id = message.experiment_id;
  event.request_id = message.request_id;
  event.sequence_number = message.sequence_number;
  event.source_node = message.source_node;
  event.event_type = message.event_type;
  event.execution_mode = message.execution_mode;
  event.image_id = message.image_id;
  event.metric_name = message.metric_name;
  event.metric_value = message.metric_value;
  event.unit = message.unit;
  event.description = message.description;
  event.timestamp_ns = static_cast<std::int64_t>(message.timestamp.sec) * 1000000000LL +
    static_cast<std::int64_t>(message.timestamp.nanosec);
  return event;
}

bool MetricsNode::isLifecycleEvent(const std::string &type)
{
  return type == "REQUEST_STARTED" || type == "PROCESSING_STARTED" ||
    type == "PROCESSING_FINISHED" || type == "REQUEST_SUCCEEDED" ||
    type == "REQUEST_FAILED" || type == "REQUEST_TIMEOUT";
}

bool MetricsNode::isTerminalStatus(RequestStatus status)
{
  return status == RequestStatus::SUCCEEDED || status == RequestStatus::FAILED ||
    status == RequestStatus::TIMED_OUT;
}

bool MetricsNode::isValidExperimentId(const std::string &value)
{
  // Safe, portable identifier set: [A-Za-z0-9][A-Za-z0-9._-]{0,127}.
  if (value.empty() || value.size() > 128) {
    return false;
  }
  const auto is_alphanumeric = [](unsigned char ch) {
      return (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
             (ch >= '0' && ch <= '9');
    };
  if (!is_alphanumeric(static_cast<unsigned char>(value.front()))) {
    return false;
  }
  for (const unsigned char ch : value) {
    if (!is_alphanumeric(ch) && ch != '.' && ch != '_' && ch != '-') {
      return false;
    }
  }
  return true;
}

std::string MetricsNode::deduplicationKey(const MetricsEventData &event)
{
  if (event.event_id.empty()) {
    return {};
  }
  // IDs are scoped to publisher and experiment; length prefixes prevent ambiguous joins.
  return std::to_string(event.experiment_id.size()) + ":" + event.experiment_id +
         std::to_string(event.source_node.size()) + ":" + event.source_node + event.event_id;
}

void MetricsNode::eventCallback(thesis_interfaces::msg::MetricEvent::ConstSharedPtr message)
{
  if (!message) {
    invalid_events_.fetch_add(1);
    RCLCPP_WARN(get_logger(), "Ignoring null MetricEvent message");
    return;
  }
  if (!isValidExperimentId(message->experiment_id)) {
    invalid_events_.fetch_add(1);
    RCLCPP_WARN(get_logger(), "Rejecting MetricEvent with missing or unsafe experiment_id");
    return;
  }
  if (message->timestamp.nanosec >= kNanosecondsPerSecond) {
    invalid_events_.fetch_add(1);
    RCLCPP_WARN(get_logger(), "Ignoring MetricEvent with nanosec outside [0, 1e9)");
    return;
  }
  if (message->event_type.empty()) {
    invalid_events_.fetch_add(1);
    RCLCPP_WARN(get_logger(), "Rejecting MetricEvent with empty event_type");
    return;
  }

  const bool lifecycle_event = isLifecycleEvent(message->event_type);
  if (lifecycle_event && message->request_id.empty()) {
    invalid_events_.fetch_add(1);
    RCLCPP_WARN(get_logger(), "Lifecycle event has no request_id; preserving raw event only");
  }
  if (!lifecycle_event && !message->metric_name.empty() && !std::isfinite(message->metric_value)) {
    invalid_events_.fetch_add(1);
    invalid_measurements_.fetch_add(1);
    RCLCPP_WARN(get_logger(), "Non-finite measurement '%s' preserved in raw event log",
      message->metric_name.c_str());
  }
  if (message->event_id.empty()) {
    missing_event_ids_.fetch_add(1);
    RCLCPP_WARN(get_logger(), "MetricEvent has no event_id and cannot be deduplicated");
  }

  const auto result = enqueue(convert(*message));
  if (result == EnqueueResult::DUPLICATE) {
    duplicates_.fetch_add(1);
    RCLCPP_WARN(get_logger(), "Ignoring duplicate MetricEvent from the same source");
  } else if (result == EnqueueResult::QUEUE_FULL) {
    queue_overflows_.fetch_add(1);
    RCLCPP_ERROR(get_logger(), "Metrics queue full; event was rejected before calculation");
  } else if (result == EnqueueResult::STOPPING) {
    rejected_stopping_.fetch_add(1);
    RCLCPP_WARN(get_logger(), "Metrics node is stopping; event was rejected");
  }
}

MetricsNode::EnqueueResult MetricsNode::enqueue(MetricsEventData event)
{
  std::lock_guard<std::mutex> lock(queue_mutex_);
  if (stopping_) {
    return EnqueueResult::STOPPING;
  }
  const auto key = deduplicationKey(event);
  if (!key.empty() && recent_event_keys_.find(key) != recent_event_keys_.end()) {
    return EnqueueResult::DUPLICATE;
  }
  if (queue_.size() >= kEventQueueDepth) {
    return EnqueueResult::QUEUE_FULL;
  }

  queue_.push_back(std::move(event));
  if (!key.empty()) {
    if (deduplication_order_.size() >= kDeduplicationWindow) {
      recent_event_keys_.erase(deduplication_order_.front());
      deduplication_order_.pop_front();
    }
    deduplication_order_.push_back(key);
    recent_event_keys_.insert(key);
  }
  queue_condition_.notify_one();
  return EnqueueResult::ACCEPTED;
}

void MetricsNode::writerThreadEntry() noexcept
{
  bool unexpected_failure = false;
  try {
    writerLoop();
  } catch (const std::exception &error) {
    unexpected_failure = true;
    writer_exceptions_.fetch_add(1);
    RCLCPP_ERROR(get_logger(), "Metrics writer thread stopped after exception: %s", error.what());
  } catch (...) {
    unexpected_failure = true;
    writer_exceptions_.fetch_add(1);
    RCLCPP_ERROR(get_logger(), "Metrics writer thread stopped after an unknown exception");
  }

  if (unexpected_failure) {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    stopping_ = true;
    abandoned_events_.fetch_add(queue_.size());
    queue_.clear();
  }
  // Ensure an unexpected exception still attempts to flush and close opened files.
  try {
    if (!csv_writer_->close()) {
      persistence_failures_.fetch_add(1);
    }
  } catch (const std::exception &error) {
    persistence_failures_.fetch_add(1);
    RCLCPP_ERROR(get_logger(), "Failed to close metric CSV files: %s", error.what());
  } catch (...) {
    persistence_failures_.fetch_add(1);
    RCLCPP_ERROR(get_logger(), "Failed to close metric CSV files: unknown exception");
  }
}

void MetricsNode::writerLoop()
{
  std::set<std::pair<std::string, std::string>> active_requests;
  while (true) {
    MetricsEventData event;
    {
      std::unique_lock<std::mutex> lock(queue_mutex_);
      queue_condition_.wait(lock, [this]() {return stopping_ || !queue_.empty();});
      if (queue_.empty() && stopping_) {
        break;
      }
      event = std::move(queue_.front());
      queue_.pop_front();
    }
    try {
      processAndWriteEvent(event, active_requests);
    } catch (const std::exception &error) {
      writer_exceptions_.fetch_add(1);
      RCLCPP_ERROR(get_logger(), "Failed to process queued metric event: %s", error.what());
      if (!csv_writer_->writeRawEvent(event)) {
        persistence_failures_.fetch_add(1);
      }
    } catch (...) {
      writer_exceptions_.fetch_add(1);
      RCLCPP_ERROR(get_logger(), "Failed to process queued metric event: unknown exception");
      if (!csv_writer_->writeRawEvent(event)) {
        persistence_failures_.fetch_add(1);
      }
    }
  }

  // Preserve every accepted, nonterminal request as its last observed state at shutdown.
  for (const auto &identity : active_requests) {
    try {
      const auto metrics = calculator_.calculateRequestMetrics(identity.first, identity.second);
      if (!isTerminalStatus(metrics.status) && !csv_writer_->writeRequestMetrics(metrics)) {
        persistence_failures_.fetch_add(1);
      }
    } catch (const std::exception &error) {
      writer_exceptions_.fetch_add(1);
      RCLCPP_ERROR(get_logger(), "Failed to persist incomplete request '%s': %s",
        identity.second.c_str(), error.what());
    } catch (...) {
      writer_exceptions_.fetch_add(1);
      RCLCPP_ERROR(get_logger(), "Failed to persist incomplete request '%s': unknown exception",
        identity.second.c_str());
    }
  }
}

void MetricsNode::processAndWriteEvent(
  const MetricsEventData &event,
  std::set<std::pair<std::string, std::string>> &active_requests)
{
  bool transition_accepted = false;
  RequestMetrics metrics;
  RequestMetrics previous_metrics;
  if (isLifecycleEvent(event.event_type) && !event.request_id.empty()) {
    previous_metrics = calculator_.calculateRequestMetrics(event.experiment_id, event.request_id);
    transition_accepted = calculator_.processEvent(event);
    if (transition_accepted) {
      if (!previous_metrics.request_id.empty() && !previous_metrics.execution_mode.empty() &&
        !event.execution_mode.empty() && previous_metrics.execution_mode != event.execution_mode)
      {
        mode_conflicts_.fetch_add(1);
        RCLCPP_WARN(get_logger(),
          "Request '%s' in experiment '%s' changed execution_mode from '%s' to '%s'; keeping start mode",
          event.request_id.c_str(), event.experiment_id.c_str(),
          previous_metrics.execution_mode.c_str(), event.execution_mode.c_str());
      }
      metrics = calculator_.calculateRequestMetrics(event.experiment_id, event.request_id);
      const auto identity = std::make_pair(event.experiment_id, event.request_id);
      if (isTerminalStatus(metrics.status)) {
        active_requests.erase(identity);
      } else {
        active_requests.insert(identity);
      }
    }
  }

  if (!csv_writer_->writeRawEvent(event)) {
    persistence_failures_.fetch_add(1);
  }
  if (transition_accepted && isTerminalStatus(metrics.status)) {
    if (!csv_writer_->writeRequestMetrics(metrics)) {
      persistence_failures_.fetch_add(1);
    }
  }
}

