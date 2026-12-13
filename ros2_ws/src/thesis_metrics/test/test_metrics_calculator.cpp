
#include "metrics_calc_algo.hpp"

#include <gtest/gtest.h>

#include <cstdint>
#include <string>

namespace
{

MetricsEventData makeEvent(
  const std::string & experiment_id,
  const std::string & request_id,
  const std::string & event_type,
  std::int64_t timestamp_ns,
  const std::string & execution_mode = "LOCAL")
{
  MetricsEventData result;

  result.experiment_id = experiment_id;
  result.request_id = request_id;
  result.event_type = event_type;
  result.timestamp_ns = timestamp_ns;
  result.execution_mode = execution_mode;

  return result;
}

}  // namespace


TEST(
  MetricsCalculator,
  BasicLifecycleProducesFinalMetrics)
{
  MetricsCalculator calculator;

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "req", "REQUEST_STARTED", 10)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "req", "PROCESSING_STARTED", 20)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "req", "PROCESSING_FINISHED", 40)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "req", "REQUEST_SUCCEEDED", 50)));

  const auto metrics =
    calculator.calculateRequestMetrics("exp", "req");

  EXPECT_EQ(metrics.status, RequestStatus::SUCCEEDED);

  ASSERT_TRUE(metrics.processing_time_ms.has_value());
  ASSERT_TRUE(metrics.end_to_end_time_ms.has_value());

  // Processing: (40 - 20) ns = 0.00002 ms.
  EXPECT_DOUBLE_EQ(
    *metrics.processing_time_ms,
    0.00002);

  // End-to-end: (50 - 10) ns = 0.00004 ms.
  EXPECT_DOUBLE_EQ(
    *metrics.end_to_end_time_ms,
    0.00004);
}


TEST(
  MetricsCalculator,
  NewOrUnknownRequestIsNotStarted)
{
  RequestMetrics fresh;

  EXPECT_EQ(
    fresh.status,
    RequestStatus::NOT_STARTED);

  MetricsCalculator calculator;

  const auto metrics =
    calculator.calculateRequestMetrics(
    "missing_experiment",
    "missing_request");

  EXPECT_EQ(
    metrics.status,
    RequestStatus::NOT_STARTED);
}


TEST(
  MetricsCalculator,
  SimulationTimeZeroAndValidZeroDurationAreSupported)
{
  MetricsCalculator calculator;

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "zero", "REQUEST_STARTED", 0)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "zero", "PROCESSING_STARTED", 100000000)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "zero", "PROCESSING_FINISHED", 100000000)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "zero", "REQUEST_SUCCEEDED", 350000000)));

  const auto metrics =
    calculator.calculateRequestMetrics("exp", "zero");

  ASSERT_TRUE(metrics.has_request_start);
  EXPECT_EQ(metrics.request_start_ns, 0);

  ASSERT_TRUE(metrics.processing_time_ms.has_value());

  EXPECT_DOUBLE_EQ(
    *metrics.processing_time_ms,
    0.0);

  EXPECT_EQ(
    metrics.processing_duration_validity,
    DurationValidity::VALID);

  ASSERT_TRUE(metrics.end_to_end_time_ms.has_value());

  EXPECT_DOUBLE_EQ(
    *metrics.end_to_end_time_ms,
    350.0);
}


TEST(
  MetricsCalculator,
  TimeoutBeforeProcessingHasOnlyEndToEndDuration)
{
  MetricsCalculator calculator;

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "timeout", "REQUEST_STARTED", 0)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "timeout", "REQUEST_TIMEOUT", 100000000)));

  const auto metrics =
    calculator.calculateRequestMetrics("exp", "timeout");

  EXPECT_EQ(
    metrics.status,
    RequestStatus::TIMED_OUT);

  EXPECT_FALSE(metrics.processing_time_ms.has_value());

  EXPECT_EQ(
    metrics.processing_duration_validity,
    DurationValidity::UNAVAILABLE);

  ASSERT_TRUE(metrics.end_to_end_time_ms.has_value());

  EXPECT_DOUBLE_EQ(
    *metrics.end_to_end_time_ms,
    100.0);
}


TEST(
  MetricsCalculator,
  TerminalRequestRejectsLaterLifecycleEvents)
{
  MetricsCalculator calculator;

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "req", "REQUEST_STARTED", 1)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "req", "REQUEST_SUCCEEDED", 2)));

  // A terminal request must not accept later lifecycle events.
  EXPECT_FALSE(calculator.processEvent(
    makeEvent("exp", "req", "PROCESSING_STARTED", 3)));

  const auto metrics =
    calculator.calculateRequestMetrics("exp", "req");

  EXPECT_EQ(
    metrics.status,
    RequestStatus::SUCCEEDED);
}


TEST(
  MetricsCalculator,
  InvalidTimestampOrderIsNotReportedAsZeroDuration)
{
  MetricsCalculator calculator;

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "req", "REQUEST_STARTED", 200)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "req", "PROCESSING_STARTED", 300)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "req", "PROCESSING_FINISHED", 250)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "req", "REQUEST_SUCCEEDED", 400)));

  const auto metrics =
    calculator.calculateRequestMetrics("exp", "req");

  EXPECT_FALSE(metrics.processing_time_ms.has_value());

  EXPECT_EQ(
    metrics.processing_duration_validity,
    DurationValidity::INVALID_ORDER);
}


TEST(
  MetricsCalculator,
  InterleavedAndSameNamedRequestsRemainIsolated)
{
  MetricsCalculator calculator;

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("experiment_a", "same", "REQUEST_STARTED", 0)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("experiment_b", "same", "REQUEST_STARTED", 1000)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("experiment_a", "same", "REQUEST_TIMEOUT", 100)));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("experiment_b", "same", "REQUEST_TIMEOUT", 1300)));

  const auto first =
    calculator.calculateRequestMetrics("experiment_a", "same");

  const auto second =
    calculator.calculateRequestMetrics("experiment_b", "same");

  ASSERT_TRUE(first.end_to_end_time_ms.has_value());
  ASSERT_TRUE(second.end_to_end_time_ms.has_value());

  EXPECT_DOUBLE_EQ(
    *first.end_to_end_time_ms,
    0.0001);

  EXPECT_DOUBLE_EQ(
    *second.end_to_end_time_ms,
    0.0003);
}


TEST(
  MetricsCalculator,
  RequestStartModeIsPreserved)
{
  MetricsCalculator calculator;

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "req", "REQUEST_STARTED", 0, "EDGE")));

  EXPECT_TRUE(calculator.processEvent(
    makeEvent("exp", "req", "PROCESSING_STARTED", 1, "LOCAL")));

  const auto metrics =
    calculator.calculateRequestMetrics("exp", "req");

  EXPECT_EQ(
    metrics.execution_mode,
    "EDGE");
}