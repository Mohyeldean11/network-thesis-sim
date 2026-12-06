#include "thesis_metrics/csv_writer.hpp"

#include <gtest/gtest.h>

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <utility>
#include <vector>

namespace
{
class TemporaryDirectory
{
public:
  TemporaryDirectory()
  {
    const auto nonce = std::chrono::steady_clock::now().time_since_epoch().count();
    path_ = std::filesystem::temp_directory_path() /
      ("thesis_metrics_csv_test_" + std::to_string(nonce));
    std::filesystem::create_directories(path_);
  }
  ~TemporaryDirectory()
  {
    std::error_code error;
    std::filesystem::remove_all(path_, error);
  }
  const std::filesystem::path &path() const {return path_;}

private:
  std::filesystem::path path_;
};

MetricsEventData rawEvent(const std::string &experiment, const std::string &event_id)
{
  MetricsEventData event;
  event.experiment_id = experiment;
  event.event_id = event_id;
  event.event_type = "NETWORK_SAMPLE";
  event.metric_name = "bandwidth";
  event.metric_value = 10.25;
  event.unit = "Mbps";
  return event;
}

std::vector<std::filesystem::path> findFiles(
  const std::filesystem::path &root,
  const std::string &filename)
{
  std::vector<std::filesystem::path> result;
  if (!std::filesystem::exists(root)) {return result;}
  for (const auto &entry : std::filesystem::recursive_directory_iterator(root)) {
    if (entry.is_regular_file() && entry.path().filename() == filename) {
      result.push_back(entry.path());
    }
  }
  return result;
}

std::string readFile(const std::filesystem::path &path)
{
  std::ifstream input(path);
  return std::string(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

std::size_t countLines(const std::filesystem::path &path)
{
  std::ifstream input(path);
  std::size_t count = 0;
  std::string line;
  while (std::getline(input, line)) {++count;}
  return count;
}
}

TEST(CsvWriter, CSVFieldsAreEscapedAndZeroValuedMetricsRemainNumeric)
{
  TemporaryDirectory temporary;
  CsvWriter writer(temporary.path().string(), "run_test");
  auto event = rawEvent("experiment", "id,with,comma");
  event.description = "quoted \"text\"\nand newline";
  ASSERT_TRUE(writer.writeRawEvent(event));

  RequestMetrics metrics;
  metrics.experiment_id = "experiment";
  metrics.request_id = "request";
  metrics.status = RequestStatus::SUCCEEDED;
  metrics.has_request_start = true;
  metrics.has_processing_start = true;
  metrics.has_processing_finish = true;
  metrics.has_request_finish = true;
  metrics.request_start_ns = 0;
  metrics.processing_start_ns = 0;
  metrics.processing_finish_ns = 0;
  metrics.request_finish_ns = 0;
  metrics.processing_time_ms = 0.0;
  metrics.end_to_end_time_ms = 0.0;
  ASSERT_TRUE(writer.writeRequestMetrics(metrics));
  ASSERT_TRUE(writer.close());

  const auto raw_files = findFiles(temporary.path(), "raw_events.csv");
  const auto request_files = findFiles(temporary.path(), "request_metrics.csv");
  ASSERT_EQ(raw_files.size(), 1U);
  ASSERT_EQ(request_files.size(), 1U);
  const auto raw = readFile(raw_files.front());
  EXPECT_NE(raw.find("\"id,with,comma\""), std::string::npos);
  EXPECT_NE(raw.find("\"quoted \"\"text\"\"\nand newline\""), std::string::npos);
  const auto request = readFile(request_files.front());
  EXPECT_NE(request.find("\"request\",\"experiment\",\"run_test\",\"\",0,0,0,0,0,0,SUCCEEDED"),
    std::string::npos);
}

TEST(CsvWriter, DifferentExperimentIdsWithSameSlugUseDifferentDirectories)
{
  TemporaryDirectory temporary;
  CsvWriter writer(temporary.path().string(), "run_test");
  ASSERT_TRUE(writer.writeRawEvent(rawEvent("EDGE/10MBPS", "event_a")));
  ASSERT_TRUE(writer.writeRawEvent(rawEvent("EDGE_10MBPS", "event_b")));
  ASSERT_TRUE(writer.close());

  const auto raw_files = findFiles(temporary.path(), "raw_events.csv");
  ASSERT_EQ(raw_files.size(), 2U);
  EXPECT_NE(raw_files[0].parent_path().parent_path(), raw_files[1].parent_path().parent_path());
  bool found_first = false;
  bool found_second = false;
  for (const auto &path : raw_files) {
    const auto contents = readFile(path);
    found_first = found_first || contents.find("\"EDGE/10MBPS\"") != std::string::npos;
    found_second = found_second || contents.find("\"EDGE_10MBPS\"") != std::string::npos;
  }
  EXPECT_TRUE(found_first);
  EXPECT_TRUE(found_second);
}

TEST(CsvWriter, ReusedRunIdCreatesANewRunInsteadOfAppending)
{
  TemporaryDirectory temporary;
  {
    CsvWriter writer(temporary.path().string(), "same_run");
    ASSERT_TRUE(writer.writeRawEvent(rawEvent("experiment", "first")));
    ASSERT_TRUE(writer.close());
  }
  {
    CsvWriter writer(temporary.path().string(), "same_run");
    ASSERT_TRUE(writer.writeRawEvent(rawEvent("experiment", "second")));
    ASSERT_TRUE(writer.close());
  }
  const auto raw_files = findFiles(temporary.path(), "raw_events.csv");
  ASSERT_EQ(raw_files.size(), 2U);
  EXPECT_NE(raw_files[0].parent_path(), raw_files[1].parent_path());
}

TEST(CsvWriter, FailedInitializationDoesNotPoisonLaterRetry)
{
  TemporaryDirectory temporary;
  const auto blocked_root = temporary.path() / "blocked_root";
  {
    std::ofstream blocker(blocked_root);
    blocker << "not a directory";
  }

  CsvWriter writer(blocked_root.string(), "retry_run");
  EXPECT_FALSE(writer.writeRawEvent(rawEvent("experiment", "first_attempt")));
  std::filesystem::remove(blocked_root);
  std::filesystem::create_directories(blocked_root);
  EXPECT_TRUE(writer.writeRawEvent(rawEvent("experiment", "retry")));
  EXPECT_TRUE(writer.close());
}

TEST(CsvWriter, BasicLifecycleStoresFourRawEventsAndOneFinalRequestRow)
{
  TemporaryDirectory temporary;
  MetricsCalculator calculator;
  CsvWriter writer(temporary.path().string(), "lifecycle_run");
  const std::vector<std::pair<std::string, std::int64_t>> lifecycle = {
    {"REQUEST_STARTED", 10},
    {"PROCESSING_STARTED", 20},
    {"PROCESSING_FINISHED", 40},
    {"REQUEST_SUCCEEDED", 50}};

  for (std::size_t index = 0; index < lifecycle.size(); ++index) {
    auto event = rawEvent("experiment", "event_" + std::to_string(index));
    event.request_id = "request";
    event.event_type = lifecycle[index].first;
    event.timestamp_ns = lifecycle[index].second;
    ASSERT_TRUE(calculator.processEvent(event));
    ASSERT_TRUE(writer.writeRawEvent(event));
    if (index + 1 == lifecycle.size()) {
      ASSERT_TRUE(writer.writeRequestMetrics(
        calculator.calculateRequestMetrics("experiment", "request")));
    }
  }
  ASSERT_TRUE(writer.close());

  const auto raw_files = findFiles(temporary.path(), "raw_events.csv");
  const auto request_files = findFiles(temporary.path(), "request_metrics.csv");
  ASSERT_EQ(raw_files.size(), 1U);
  ASSERT_EQ(request_files.size(), 1U);
  EXPECT_EQ(countLines(raw_files.front()), 5U);  // header plus four events
  EXPECT_EQ(countLines(request_files.front()), 2U);  // header plus one terminal row
}

TEST(CsvWriter, MissingAndInvalidDurationsAreBlankButZeroTimestampIsPresent)
{
  TemporaryDirectory temporary;
  CsvWriter writer(temporary.path().string(), "validity_run");
  RequestMetrics metrics;
  metrics.experiment_id = "experiment";
  metrics.request_id = "invalid_order";
  metrics.status = RequestStatus::TIMED_OUT;
  metrics.has_request_start = true;
  metrics.has_processing_start = true;
  metrics.has_processing_finish = true;
  metrics.has_request_finish = true;
  metrics.request_start_ns = 0;
  metrics.processing_start_ns = 300;
  metrics.processing_finish_ns = 250;
  metrics.request_finish_ns = 100;
  metrics.processing_duration_validity = DurationValidity::INVALID_ORDER;
  metrics.end_to_end_time_ms = 0.0001;

  ASSERT_TRUE(writer.writeRequestMetrics(metrics));
  ASSERT_TRUE(writer.close());
  const auto request_files = findFiles(temporary.path(), "request_metrics.csv");
  ASSERT_EQ(request_files.size(), 1U);
  const auto content = readFile(request_files.front());
  EXPECT_NE(content.find("\"invalid_order\",\"experiment\",\"validity_run\",\",0,300,250,100,,"),
    std::string::npos);
  EXPECT_NE(content.find(",TIMED_OUT\n"), std::string::npos);
}
