#include "metrics_calc_algo.hpp"

std::string MetricsCalculator::makeRequestKey(const std::string &experiment_id,const std::string &request_id)
{
  // The length prefix makes the composite unambiguous when IDs contain punctuation.
  return (std::to_string(experiment_id.size()) + ":" + experiment_id + request_id);

}

RequestStatus MetricsCalculator::ProcessRequestStatus(const std::string input_EventType)
{
  // RequestStatus next_status;

  if (input_EventType == "REQUEST_STARTED") 
  {
    return RequestStatus::PENDING;
  }
  if (input_EventType == "PROCESSING_STARTED")
  {
    return RequestStatus::PROCESSING;
  }
  if (input_EventType == "PROCESSING_FINISHED")
  {
    return RequestStatus::AWAITING_RESULT;
  }
  if (input_EventType == "REQUEST_SUCCEEDED")
  {
    return RequestStatus::SUCCEEDED;
  }
  if (input_EventType == "REQUEST_FAILED")
  {
    return RequestStatus::FAILED;
  }
  if (input_EventType == "REQUEST_TIMEOUT")
  {
    return RequestStatus::TIMED_OUT;
  } 

  return RequestStatus::INVALID;
}

bool MetricsCalculator::processMeasurement(const MetricsEventData &event)
{
  //1.validate the event type
  if(event.event_type != "PERCEPTION_RESULT_RECEIVED")
  {
    return false;
  }
  //2. validating the request correlation identifiers
  if(event.experiment_id.empty() || event.request_id.empty())
  {
    return false;
  }
  //3.validate the measured value
  if(!std::isfinite(event.metric_value) || event.metric_value < 0.0)
  {
    return false;
  }
  //4. finding the request that this measurement value belongs to
  const auto key = makeRequestKey(event.experiment_id,event.request_id);
  const auto it = request_data_.find(key);
  if(it == request_data_.end())
  {
    return false;
  }
  //5.associate the measurement with the correct field
  //all major measurements must be reported in ms
  if(event.unit != "ms")
  {
    return false;
  }
  RequestMetrics &request = it->second;
  if(event.metric_name == "action_reported_processing_time_ms")
  {
    if(request.action_reported_processing_time_ms.has_value())
    {
      //duplicate meas. so returning
      return false ;
    }
    request.action_reported_processing_time_ms = event.metric_value;
  }
  else if(event.metric_name == "image_conversion_time_ms")
  {
    if(request.image_conversion_time_ms.has_value())
    {
      return false;
    }
    request.image_conversion_time_ms = event.metric_value;
  }
  else if(event.metric_name == "perception_total_execution_time_ms")
  {
    if(request.perception_total_execution_time_ms.has_value())
    {
      return false;
    }
    request.perception_total_execution_time_ms = event.metric_value;
  }
  else
  {
    return false;
  }
  return true;
}

bool MetricsCalculator::processEvent(const MetricsEventData &event)
{
  // Correlation identifiers are mandatory.
  if (event.experiment_id.empty() || event.request_id.empty())
  {
    return false;
  }

    //Negative timestamps are rejected. This also ensures that subtracting two ordered timestamps cannot overflow signed int64_t.
    if (event.timestamp_ns < 0)
    {
      return false;
    }

  //transitioning the next status
  const RequestStatus next_status = ProcessRequestStatus(event.event_type);

  //checking the next status if it's correct
  if(next_status == RequestStatus::INVALID)
  {
    return false;
  }

  //creating a request key
  const auto key = makeRequestKey(event.experiment_id, event.request_id);

  //checking for the existing key if possible
  const auto existing = request_data_.find(key);

  //if current status is not assigned , we assign it to the NOT STARTED ,, HOWEVER if it had a status from before we assign it to the next status
  const auto current_status = (existing == request_data_.end() ? RequestStatus::NOT_STARTED : existing->second.status);

  if (!isValidTransition(current_status, next_status))
  {
    return false;
  }

  auto &request = request_data_[key];

  //assigning the ids for request and experiments
  request.request_id = event.request_id;
  request.experiment_id = event.experiment_id;

  if (event.event_type == "REQUEST_STARTED")
  {
    request.execution_mode = event.execution_mode;
    request.request_start_ns = event.timestamp_ns;
    request.has_request_start = true;
  }
  else if (event.event_type == "PROCESSING_STARTED")
  {
    request.processing_start_ns = event.timestamp_ns;
    request.has_processing_start = true;
  }
  else if (event.event_type == "PROCESSING_FINISHED")
  {
    request.processing_finish_ns = event.timestamp_ns;
    request.has_processing_finish = true;
  }
  else
  {
    // Terminal events (success, failure, timeout) close the request.
    request.request_finish_ns = event.timestamp_ns;
    request.has_request_finish = true;
  }

  //assigning the current status to be the next status
  request.status = next_status;

  return true;
}


bool MetricsCalculator::isValidTransition(RequestStatus current, RequestStatus next) const
{

  switch (current) 
  {
    case RequestStatus::NOT_STARTED:
      return  next == RequestStatus::PENDING ||
              next == RequestStatus::FAILED ||
              next == RequestStatus::TIMED_OUT;

    case RequestStatus::PENDING:
      // A success result can arrive even when a publisher omitted processing events.
      return  next == RequestStatus::PROCESSING ||
              next == RequestStatus::SUCCEEDED ||
              next == RequestStatus::FAILED ||
              next == RequestStatus::TIMED_OUT;

    case RequestStatus::PROCESSING:

      return  next == RequestStatus::AWAITING_RESULT ||
              next == RequestStatus::FAILED ||
              next == RequestStatus::TIMED_OUT;

    case RequestStatus::AWAITING_RESULT:
      return  next == RequestStatus::SUCCEEDED ||
              next == RequestStatus::FAILED ||
              next == RequestStatus::TIMED_OUT;

    case RequestStatus::SUCCEEDED:
    case RequestStatus::FAILED:
    case RequestStatus::TIMED_OUT:
    case RequestStatus::INVALID:
      return false;
  }
  return false;
}
RequestMetrics MetricsCalculator::calculateRequestMetrics(const std::string& experiment_id,const std::string& request_id) const
{
  const auto it =request_data_.find(makeRequestKey(experiment_id, request_id));
  if (it == request_data_.end())
  {
    return RequestMetrics{};
  }
  
  RequestMetrics result = it->second;
  // Processing duration is valid only when both events exist and are
  // ordered within the same compatible clock domain.
  if (result.has_processing_start && result.has_processing_finish)
  {
    if (result.processing_finish_ns >= result.processing_start_ns)
    {
      const std::int64_t duration_ns = result.processing_finish_ns - result.processing_start_ns;
      result.lifecycle_processing_time_ms = static_cast<double>(duration_ns) / 1'000'000.0;
      result.processing_duration_validity = DurationValidity::VALID;
    }
    else
    {
      result.lifecycle_processing_time_ms.reset();
      result.processing_duration_validity = DurationValidity::INVALID_ORDER;
    }
  }
  else
  {
    result.lifecycle_processing_time_ms.reset();
    result.processing_duration_validity = DurationValidity::UNAVAILABLE;
  }
  // End-to-end duration uses request start and terminal-event timestamps.
  if (result.has_request_start && result.has_request_finish)
  {
    if (result.request_finish_ns >= result.request_start_ns)
    {
      const std::int64_t duration_ns = result.request_finish_ns - result.request_start_ns;
      result.end_to_end_time_ms = static_cast<double>(duration_ns) / 1'000'000.0;
      result.end_to_end_duration_validity = DurationValidity::VALID;
    }
    else
    {
      result.end_to_end_time_ms.reset();
      result.end_to_end_duration_validity = DurationValidity::INVALID_ORDER;
    }
  }
  else
  {
    result.end_to_end_time_ms.reset();
    result.end_to_end_duration_validity = DurationValidity::UNAVAILABLE;
  }
  return result;
}