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
  //maximum queue depth during runtime to prevent unnecessary memory expansion
constexpr std::size_t kEventQueueDepth = 1000;
  //duplicate window for storing ,if a duplicate id was accessed it gets automatically dropped
constexpr std::size_t kDeduplicationWindow = 10000;
  //for validating ROS timestamp
constexpr std::uint32_t kNanosecondsPerSecond = 1000000000U;

std::string defaultRunId()
{
    //getting time now from the chrono clock
  const auto now = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());

    //getting the time now and initializing a time object from local time
  std::tm local_time{};
    //converting time to lcal time calender style
  localtime_r(&now, &local_time);

    //outing the time inside a result ostream time
  std::ostringstream result;
  result << "run_" << std::put_time(&local_time, "%Y%m%d_%H%M%S");

  return result.str();
}
}

MetricsNode::MetricsNode()
:Node("metrics_node")
{
  //argument for the node folder root "output root",if not used  default is used "experiments"
  output_root_ = declare_parameter<std::string>("output_root", "experiments");

  const auto run_id = declare_parameter<std::string>("run_id", defaultRunId());
  //creating a unique pointer of an object from the csv writer class
  csv_writer_ = std::make_unique<CsvWriter>(output_root_, run_id);

  // creating a quality of service object between pubs and subs ,,,we are defining the history keep policy so kEventQueueDepth is used
  //making it reliable rather than best effeciency to make sure all messages are reachable to the buffer
  const auto qos = rclcpp::QoS(rclcpp::KeepLast(kEventQueueDepth)).reliable();

  //creating a subscriber of type msg::metricevent ,using the message ,qos , and binding both the callbackfunction event and 1 parameter for this callback
  subscription_ = create_subscription<thesis_interfaces::msg::MetricEvent>("/metrics/events", qos, std::bind(&MetricsNode::eventCallback, this, std::placeholders::_1));

  //creating a thread as when we receive a message and write it in the csv we dont want to be stuck also inside this operation until it finish so we create a thread and leave it
  writer_thread_ = std::thread(&MetricsNode::writerThreadEntry, this);

  //logging the data of the  of creating the node on screen
  RCLCPP_INFO
  (
    get_logger(),
    "Listening on /metrics/events; CSV root: %s",
    output_root_.c_str()
  );
}

//destructor of the node class
MetricsNode::~MetricsNode()
{
  //stopping the subscription
  subscription_.reset();

  //creating mutex lock for multithreading using the queue //RAII resource acquisation IS initialization
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    //setting the stopping condition for the writer thread
    stopping_ = true;
  }
  //notifying the writer thread to wake up and check that stopping condition is true so we can exit
  queue_condition_.notify_one();
  //checking if the writer thread is running to join the process
  if (writer_thread_.joinable()) 
  {
    writer_thread_.join();
  }
  //logging the data at the end of the node working
  RCLCPP_INFO(
    get_logger(),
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
    static_cast<unsigned long long>(abandoned_events_.load())
  );
}

//converting ros2 msg into c++ datastructure
MetricsEventData MetricsNode::convert(const thesis_interfaces::msg::MetricEvent & message)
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
  event.metric_text = message.metric_text;
  event.timestamp_ns = static_cast<std::int64_t>((message.timestamp.sec) * 1000000000LL +
    static_cast<std::int64_t>(message.timestamp.nanosec));
  return event;
}

//decide whether an event should be sent through the request lifecycle calculator
bool MetricsNode::isLifecycleEvent(const std::string & type)
{
  return
    type == "REQUEST_STARTED" ||
    type == "PROCESSING_STARTED" ||
    type == "PROCESSING_FINISHED" ||
    type == "REQUEST_SUCCEEDED" ||
    type == "REQUEST_FAILED" ||
    type == "REQUEST_TIMEOUT"
  ;
}

//Terminal status means that a request has reached its final state.
bool MetricsNode::isTerminalStatus(RequestStatus status)
{
  return
    status == RequestStatus::SUCCEEDED ||
    status == RequestStatus::FAILED ||
    status == RequestStatus::TIMED_OUT
  ;
}
//checks whether an experiment ID follows an accepted naming format.
bool MetricsNode::isValidExperimentId(const std::string & value)
{
  // Safe, portable identifier set: [A-Za-z0-9][A-Za-z0-9._-]{0,127}.]
  //the string contains no characters.
  //the string exceeds the permitted length.
  if (value.empty() || value.size() > 128) {
    return false;
  }

  const auto is_alphanumeric = [](unsigned char ch)
    {
      return
        (ch >= 'a' && ch <= 'z') ||
        (ch >= 'A' && ch <= 'Z') ||
        (ch >= '0' && ch <= '9')
      ;
    };
  //the accepted format requires the ID to start with a letter or number.
  if (!is_alphanumeric(static_cast<unsigned char>(value.front()))) {
    return false;
  }
  //Validate every character
  for(const unsigned char ch : value) {
    if (!is_alphanumeric(ch) && ch != '.' && ch != '_' && ch != '-') {
      return false;
    }
  }
  return true;
}

//generate a key that identifies an event for duplicate detection.
std::string MetricsNode::deduplicationKey(const MetricsEventData & event)
{
  if (event.event_id.empty()) {
    return {};
  }
  // IDs are scoped to publisher and experiment; length prefixes prevent ambiguous joins.
  return
    std::to_string(event.experiment_id.size()) + ":" + event.experiment_id +
    std::to_string(event.source_node.size()) + ":" + event.source_node + event.event_id
  ;
}

//receive incoming ROS2 messages, perform basic validation, convert them into  internal data structure, and send them to the queue.
void MetricsNode::eventCallback(thesis_interfaces::msg::MetricEvent::ConstSharedPtr message)
{
  //if message  is empty we add invalid events and throw a warning then return
  if(!message) {
    invalid_events_.fetch_add(1);
    RCLCPP_WARN
    (
      get_logger(),
      "Ignoring null MetricEvent message"
    );
    return;
  }
  //checking if it's a valid experiment
  if(!isValidExperimentId(message->experiment_id)) {
    //If the experiment ID is invalid, we reject the entire event.
    invalid_events_.fetch_add(1);
    RCLCPP_WARN
    (
      get_logger(),
      "Rejecting MetricEvent with missing or unsafe experiment_id"
    );
    return;
  }
  //If the timestamp is invalid, the event is rejected.
  if(message->timestamp.nanosec >= kNanosecondsPerSecond) {
    invalid_events_.fetch_add(1);
    RCLCPP_WARN
    (
      get_logger(),
      "Ignoring MetricEvent with nanosec outside [0, 1e9)"
    );
    return;
  }
  //An event without an event type is not useful for our processing.
  if(message->event_type.empty()) {
    invalid_events_.fetch_add(1);
    RCLCPP_WARN
    (
      get_logger(),
      "Rejecting MetricEvent with empty event_type"
    );
    return;
  }
  //Identify lifecycle events
  const bool lifecycle_event = isLifecycleEvent(message->event_type);
  //checking if the event lifecycle and the message id is empty we add another invalid event
  if(lifecycle_event && message->request_id.empty()) {
    invalid_events_.fetch_add(1);
    RCLCPP_WARN
    (
      get_logger(),
      "Lifecycle event has no request_id; preserving raw event only"
    );
  }
  //checks whether the numerical value is finite.
  if(!lifecycle_event && !message->metric_name.empty() && !std::isfinite(message->metric_value)) {
    invalid_events_.fetch_add(1);
    invalid_measurements_.fetch_add(1);
    RCLCPP_WARN
    (
      get_logger(),
      "Non-finite measurement '%s' preserved in raw event log",
      message->metric_name.c_str()
    );
  }


  if(message->event_id.empty()) {
    missing_event_ids_.fetch_add(1);
    RCLCPP_WARN
    (
      get_logger(),
      "MetricEvent has no event_id and cannot be deduplicated"
    );
  }
  //adding the message to the queue with dereferencing the message and converting it at the same time to the MetricsEventData types
  const auto result = enqueue(convert(*message));

  //handling the result if it's a duplicate we increment the duplicate counter
  if(result == EnqueueResult::DUPLICATE) {
    duplicates_.fetch_add(1);
    RCLCPP_WARN
    (
      get_logger(),
      "Ignoring duplicate MetricEvent from the same source"
    );
  }
  //handling the result if the queue is full we increment the overflow counter
  else if(result == EnqueueResult::QUEUE_FULL) {
    queue_overflows_.fetch_add(1);
    RCLCPP_ERROR
    (
      get_logger(),
      "Metrics queue full; event was rejected before calculation"
    );
  }
  //handling the result if it's stopping we increment the stopping counter
  else if(result == EnqueueResult::STOPPING) {
    rejected_stopping_.fetch_add(1);
    RCLCPP_WARN
    (
      get_logger(),
      "Metrics node is stopping; event was rejected"
    );
  }
  //for the ACCEPTED it goes automatically to be in the queue
}

//the enqueue function to add messages to the metrics and also to the CSVwriter
MetricsNode::EnqueueResult MetricsNode::enqueue(MetricsEventData event)
{
  //adding a queue mutex to prevent data corruption (RAII)
  std::lock_guard<std::mutex> lock(queue_mutex_);
  //if the queue is stopping then we make the enqueue result stopping for the thread of the node to  be exiting safely
  if (stopping_)
  {
    return EnqueueResult::STOPPING;
  }
  //we create a key for duplicate events
  const auto key = deduplicationKey(event);
  //checking if the key is not empty and if also this key was found in the recent event key that already exists in the recent event keys we make this key of that event as duplicate event
  if (!key.empty() && recent_event_keys_.find(key) != recent_event_keys_.end())
  {
    return EnqueueResult::DUPLICATE;
  }
  //if the queue size is now bigger than the max size of the queue we return that the queue is full
  if (queue_.size() >= kEventQueueDepth)
  {
    return EnqueueResult::QUEUE_FULL;
  }
  //if all of that passed then we push back that event add to the queue
  //but first we check two queues -> the RECENT ADDED KEYS ,,,,, THE DUPLICATE KEYS
  queue_.push_back(std::move(event));
  if (!key.empty())
  {
    //here we remove duplicated keys if the duplicate size exceeded the assigned size
    if (deduplication_order_.size() >= kDeduplicationWindow)
    {

      recent_event_keys_.erase(deduplication_order_.front());

      deduplication_order_.pop_front();
    }
    //pushing back the new duplicated key
    deduplication_order_.push_back(key);
    //and inserting it inside the recent event keys as well
    recent_event_keys_.insert(key);
  }
  //notifying that an event was added to the queue and at the same time changing the enqueue result to be accepted
  queue_condition_.notify_one();
  return EnqueueResult::ACCEPTED;
}
//simply a function to initiate the writer loop thread without causing issues in the data or halt the software
void MetricsNode::writerThreadEntry() noexcept
{
  bool unexpected_failure = false;
  try
  {
    writerLoop();
  }
  //if the writer loop could not write catch an error on the spot
  catch (const std::exception & error)
  {
    //raising the failure flag
    unexpected_failure = true;
    //adding it to the failure counter
    writer_exceptions_.fetch_add(1);

    RCLCPP_ERROR
    (
      get_logger(),
      "Metrics writer thread stopped after exception: %s",
      error.what()
    );
  }
  catch (...)
  {
    unexpected_failure = true;
    writer_exceptions_.fetch_add(1);
    RCLCPP_ERROR
    (
      get_logger(),
      "Metrics writer thread stopped after an unknown exception"
    );
  }
  //if the failure flag was raised before we lock the mutex and stop the thread in order to not corrupt or halt the software
  if (unexpected_failure)
  {
    std::lock_guard<std::mutex> lock(queue_mutex_);
    stopping_ = true;
    abandoned_events_.fetch_add(queue_.size());
    queue_.clear();
  }
  //Ensuring an unexpected exception still attempts to flush and close opened files.
  try
  {
    if (!csv_writer_->close()) {
      persistence_failures_.fetch_add(1);
    }
  }
  catch (const std::exception & error)
  {
    persistence_failures_.fetch_add(1);
    RCLCPP_ERROR(
      get_logger(),
      "Failed to close metric CSV files: %s",
      error.what()
    );
  }
  catch (...)
  {
    persistence_failures_.fetch_add(1);
    RCLCPP_ERROR
    (
      get_logger(),
      "Failed to close metric CSV files: unknown exception"
    );
  }
}


//the loop used to write  events and again called afterwards inside the thread writer
void MetricsNode::writerLoop()
{
  std::set<std::pair<std::string, std::string>> active_requests;
  while (true)
  {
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
    try
    {
      processAndWriteEvent(event, active_requests);
    }
    catch (const std::exception & error)
    {
      writer_exceptions_.fetch_add(1);
      RCLCPP_ERROR
      (
        get_logger(),
        "Failed to process queued metric event: %s",
        error.what()
      );
      if (!csv_writer_->writeRawEvent(event))
      {
        persistence_failures_.fetch_add(1);
      }
    }
    catch (...)
    {
      writer_exceptions_.fetch_add(1);
      RCLCPP_ERROR
      (
        get_logger(),
        "Failed to process queued metric event: unknown exception"
      );
      if (!csv_writer_->writeRawEvent(event))
      {
        persistence_failures_.fetch_add(1);
      }
    }
  }

  // Preserve every accepted, nonterminal request as its last observed state at shutdown.
  for (const auto & identity : active_requests)
  {
    try
    {
      const auto metrics = calculator_.calculateRequestMetrics(identity.first, identity.second);
      if (!isTerminalStatus(metrics.status) && !csv_writer_->writeRequestMetrics(metrics))
      {
        persistence_failures_.fetch_add(1);
      }
    }
    catch (const std::exception & error)
    {
      writer_exceptions_.fetch_add(1);
      RCLCPP_ERROR
      (
        get_logger(),
        "Failed to persist incomplete request '%s': %s",
        identity.second.c_str(),
        error.what()
      );
    }
    catch (...)
    {
      writer_exceptions_.fetch_add(1);
      RCLCPP_ERROR
      (
        get_logger(),
        "Failed to persist incomplete request '%s': unknown exception",
        identity.second.c_str()
      );
    }
  }
}

//a function to process the events before writing it it takes metrics event data for the event along with the active request pair
void MetricsNode::processAndWriteEvent(const MetricsEventData & event, std::set<std::pair<std::string, std::string>> & active_requests)
{
  //a flag to check if the transition is done right
  bool transition_accepted = false;
  //the metrics variable for metrics
  RequestMetrics metrics;
  //the old metrics
  RequestMetrics previous_metrics;
  //checking if the event is accepted and the request id is not empty
  if (isLifecycleEvent(event.event_type) && !event.request_id.empty())
  {
    //we calculate here the metrics request
    previous_metrics = calculator_.calculateRequestMetrics(event.experiment_id, event.request_id);
    //we make the event if it's processed or not
    transition_accepted = calculator_.processEvent(event);
    //if the transition accepted we check for the conflicts or not
    if (transition_accepted)
    {
      //checking if the id and the request already was existing or was being worked on it
      if (!previous_metrics.request_id.empty() && !previous_metrics.execution_mode.empty() && !event.execution_mode.empty() && previous_metrics.execution_mode != event.execution_mode)
      {
        //we add the conflict counter and through a message
        mode_conflicts_.fetch_add(1);
        RCLCPP_WARN
        (
          get_logger(),
          "Request '%s' in experiment '%s' changed execution_mode from '%s' to '%s'; keeping start mode",
          event.request_id.c_str(), event.experiment_id.c_str(),
          previous_metrics.execution_mode.c_str(),
          event.execution_mode.c_str()
        );
      }
      //if not we are calculating the request metrics
      metrics = calculator_.calculateRequestMetrics(event.experiment_id, event.request_id);
      //we make them into pair to store them
      const auto identity = std::make_pair(event.experiment_id, event.request_id);

      if (isTerminalStatus(metrics.status))
      {
        active_requests.erase(identity);
      }
      else
      {
        active_requests.insert(identity);
      }
    }
    else
    {
      RCLCPP_WARN
      (
        get_logger(),
        "Rejected lifecycle event '%s' for request '%s'",
        event.event_type.c_str(),
        event.request_id.c_str()
      );
    }
  }
  else if(event.event_type == "PERCEPTION_RESULT_RECEIVED")
  {
    const bool request_summary_measurement = (event.metric_name == "action_reported_processing_time_ms" || event.metric_name == "image_conversion_time_ms" || event.metric_name == "perception_total_execution_time_ms");

    if(request_summary_measurement)
    {
      if(!calculator_.processMeasurement(event))
      {
        invalid_measurements_.fetch_add(1);
        RCLCPP_WARN
        (
          get_logger(),
          "Rejected measurement '%s' for request '%s'",
          event.metric_name.c_str(),
          event.request_id.c_str()
        );
      }
    }
  }

  // Resource snapshot measurements arrive as ordinary MetricEvent messages
  // from PlacementNode (event_type = RESOURCE_SNAPSHOT_RECEIVED). They use
  // this same generic raw-event path, so every accepted resource measurement
  // is correlated by request_id and persisted in raw_events.csv.
  if (!csv_writer_->writeRawEvent(event))
  {
    persistence_failures_.fetch_add(1);
  }
  if (transition_accepted && isTerminalStatus(metrics.status))
  {
    if (!csv_writer_->writeRequestMetrics(metrics))
    {
      persistence_failures_.fetch_add(1);
    }
  }
}
