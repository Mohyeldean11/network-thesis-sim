#include "metrics_calc_algo.hpp"

std::string MetricsCalculator::makeRequestKey(
  const std::string &experiment_id,
  const std::string &request_id)
{
  // The length prefix makes the composite unambiguous when IDs contain punctuation.
  return std::to_string(experiment_id.size()) + ":" + experiment_id + request_id;
}

bool MetricsCalculator::processEvent(const MetricsEventData &event)
{
  if (event.experiment_id.empty() || event.request_id.empty()) {
    return false;
  }

  RequestStatus next_status;
  if (event.event_type == "REQUEST_STARTED") {
    next_status = RequestStatus::PENDING;
  } else if (event.event_type == "PROCESSING_STARTED") {
    next_status = RequestStatus::PROCESSING;
  } else if (event.event_type == "PROCESSING_FINISHED") {
    next_status = RequestStatus::AWAITING_RESULT;
  } else if (event.event_type == "REQUEST_SUCCEEDED") {
    next_status = RequestStatus::SUCCEEDED;
  } else if (event.event_type == "REQUEST_FAILED") {
    next_status = RequestStatus::FAILED;
  } else if (event.event_type == "REQUEST_TIMEOUT") {
    next_status = RequestStatus::TIMED_OUT;
  } else {
    return false;
  }

  const auto key = makeRequestKey(event.experiment_id, event.request_id);
  const auto existing = request_data_.find(key);
  const auto current_status = existing == request_data_.end() ?
    RequestStatus::NOT_STARTED : existing->second.status;
  if (!isValidTransition(current_status, next_status)) {
    return false;
  }

  auto &request = request_data_[key];
  request.request_id = event.request_id;
  request.experiment_id = event.experiment_id;
  if (event.event_type == "REQUEST_STARTED") {
    request.execution_mode = event.execution_mode;
    request.request_start_ns = event.timestamp_ns;
    request.has_request_start = true;
  } else if (event.event_type == "PROCESSING_STARTED") {
    request.processing_start_ns = event.timestamp_ns;
    request.has_processing_start = true;
  } else if (event.event_type == "PROCESSING_FINISHED") {
    request.processing_finish_ns = event.timestamp_ns;
    request.has_processing_finish = true;
  } else {
    request.request_finish_ns = event.timestamp_ns;
    request.has_request_finish = true;
  }
  request.status = next_status;
  return true;
}

bool MetricsCalculator::isValidTransition(RequestStatus current, RequestStatus next) const
{
  switch (current) {
    case RequestStatus::NOT_STARTED:
      return next == RequestStatus::PENDING || next == RequestStatus::FAILED ||
             next == RequestStatus::TIMED_OUT;
    case RequestStatus::PENDING:
      // A success result can arrive even when a publisher omitted processing events.
      return next == RequestStatus::PROCESSING || next == RequestStatus::SUCCEEDED ||
             next == RequestStatus::FAILED || next == RequestStatus::TIMED_OUT;
    case RequestStatus::PROCESSING:
      return next == RequestStatus::AWAITING_RESULT || next == RequestStatus::FAILED ||
             next == RequestStatus::TIMED_OUT;
    case RequestStatus::AWAITING_RESULT:
      return next == RequestStatus::SUCCEEDED || next == RequestStatus::FAILED ||
             next == RequestStatus::TIMED_OUT;
    case RequestStatus::SUCCEEDED:
    case RequestStatus::FAILED:
    case RequestStatus::TIMED_OUT:
      return false;
  }
  return false;
}

RequestMetrics MetricsCalculator::calculateRequestMetrics(
  const std::string &experiment_id,
  const std::string &request_id) const
{
  const auto it = request_data_.find(makeRequestKey(experiment_id, request_id));
  if (it == request_data_.end()) {
    return RequestMetrics{};
  }

  RequestMetrics result = it->second;
  if (result.has_processing_start && result.has_processing_finish) {
    if (result.processing_finish_ns >= result.processing_start_ns) {
      result.processing_time_ms = static_cast<double>(
        result.processing_finish_ns - result.processing_start_ns) / 1000000.0;
      result.processing_duration_validity = DurationValidity::VALID;
    } else {
      result.processing_duration_validity = DurationValidity::INVALID_ORDER;
    }
  }

  if (result.has_request_start && result.has_request_finish) {
    if (result.request_finish_ns >= result.request_start_ns) {
      result.end_to_end_time_ms = static_cast<double>(
        result.request_finish_ns - result.request_start_ns) / 1000000.0;
      result.end_to_end_duration_validity = DurationValidity::VALID;
    } else {
      result.end_to_end_duration_validity = DurationValidity::INVALID_ORDER;
    }
  }
  return result;
}
