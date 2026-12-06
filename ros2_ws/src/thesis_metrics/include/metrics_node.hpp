#ifndef THESIS_METRICS__METRICS_NODE_HPP_
#define THESIS_METRICS__METRICS_NODE_HPP_

#include "metrics_calc_algo.hpp"
#include "rclcpp/rclcpp.hpp"
#include "thesis_interfaces/msg/metric_event.hpp"
#include "thesis_metrics/csv_writer.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <utility>
#include <unordered_set>

class MetricsNode : public rclcpp::Node
{
public:
  MetricsNode();
  ~MetricsNode() override;

private:
  enum class EnqueueResult
  {
    ACCEPTED,
    DUPLICATE,
    QUEUE_FULL,
    STOPPING
  };
  void eventCallback(thesis_interfaces::msg::MetricEvent::ConstSharedPtr message);
  void writerThreadEntry() noexcept;
  void writerLoop();
  EnqueueResult enqueue(MetricsEventData event);
  void processAndWriteEvent(
    const MetricsEventData &event,
    std::set<std::pair<std::string, std::string>> &active_requests);
  static MetricsEventData convert(const thesis_interfaces::msg::MetricEvent &message);
  static bool isLifecycleEvent(const std::string &event_type);
  static bool isTerminalStatus(RequestStatus status);
  static std::string deduplicationKey(const MetricsEventData &event);
  static bool isValidExperimentId(const std::string &experiment_id);
  std::string output_root_;
  std::unique_ptr<CsvWriter> csv_writer_;
  rclcpp::Subscription<thesis_interfaces::msg::MetricEvent>::SharedPtr subscription_;
  std::atomic<std::uint64_t> invalid_events_{0};
  std::atomic<std::uint64_t> invalid_measurements_{0};
  std::atomic<std::uint64_t> duplicates_{0};
  std::atomic<std::uint64_t> queue_overflows_{0};
  std::atomic<std::uint64_t> rejected_stopping_{0};
  std::atomic<std::uint64_t> missing_event_ids_{0};
  std::atomic<std::uint64_t> mode_conflicts_{0};
  std::atomic<std::uint64_t> persistence_failures_{0};
  std::atomic<std::uint64_t> writer_exceptions_{0};
  std::atomic<std::uint64_t> abandoned_events_{0};

  std::mutex queue_mutex_;
  std::condition_variable queue_condition_;
  std::deque<MetricsEventData> queue_;
  std::deque<std::string> deduplication_order_;
  std::unordered_set<std::string> recent_event_keys_;
  bool stopping_{false};
  std::thread writer_thread_;
  MetricsCalculator calculator_;  // accessed only by writerLoop
};

#endif  // THESIS_METRICS__METRICS_NODE_HPP_
