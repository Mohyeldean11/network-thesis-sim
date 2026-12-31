#include "csv_writer.hpp"

#include <filesystem>
#include <iomanip>
#include <initializer_list>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <utility>

namespace
{
constexpr char kRawHeader[] =
  "timestamp_ns,event_id,experiment_id,run_id,request_id,sequence_number,source_node,event_type,"
  "execution_mode,image_id,metric_name,metric_value,unit,description,metric_text\n";

constexpr char kRequestHeader[] =
  "request_id,experiment_id,run_id,execution_mode,"
  "request_start_ns,request_finish_ns,"
  "action_reported_processing_time_ms,image_conversion_time_ms,"
  "perception_total_execution_time_ms,end_to_end_time_ms,status\n";

void writeYamlString(std::ostream & output, const std::string & value)
{
  constexpr char hex_digits[] = "0123456789ABCDEF";
  output << '"';
  for (const unsigned char character : value) {
    switch (character) {
      case '"': output << "\\\""; break;
      case '\\': output << "\\\\"; break;
      case '\n': output << "\\n"; break;
      case '\r': output << "\\r"; break;
      case '\t': output << "\\t"; break;
      default:
        if (character < 0x20U || character == 0x7fU) {
          output << "\\x" << hex_digits[character >> 4U] << hex_digits[character & 0x0fU];
        } else {
          output << static_cast<char>(character);
        }
    }
  }
  output << '"';
}
}

CsvWriter::CsvWriter(std::string output_root, std::string run_id)
: output_root_(std::move(output_root)), run_id_(safePathComponent(run_id))
{}

CsvWriter::~CsvWriter() = default;

bool CsvWriter::writeRawEvent(const MetricsEventData & event)
{
  if (closed_) {
    return writeFailed("Cannot write raw event after CsvWriter::close()");
  }
  try {
    auto & files = filesFor(event.experiment_id);
    files.raw_events << event.timestamp_ns << ',' << csvEscape(event.event_id) << ',' <<
      csvEscape(event.experiment_id) << ',' << csvEscape(files.run_id) << ',' <<
      csvEscape(event.request_id) << ',' << event.sequence_number << ',' <<
      csvEscape(event.source_node) << ',' << csvEscape(event.event_type) << ',' <<
      csvEscape(event.execution_mode) << ',' << csvEscape(event.image_id) << ',' <<
      csvEscape(event.metric_name) << ',' << event.metric_value << ',' <<
      csvEscape(event.unit) << ',' << csvEscape(event.description) << ','<<;
      csvEscape(event.metric_text) << '\n';

    files.raw_events.flush();
    if (!files.raw_events) {
      return writeFailed("Raw event CSV write failed for experiment " + event.experiment_id);
    }
    return true;
  } catch (const std::exception & error) {
    return writeFailed(error.what());
  }
}
bool CsvWriter::writeRequestMetrics(const RequestMetrics & metrics)
{
  if (closed_) {
    return writeFailed("Cannot write request metrics after CsvWriter::close()");
  }

  try {
    auto & files = filesFor(metrics.experiment_id);

    files.request_metrics
      << csvEscape(metrics.request_id) << ','
      << csvEscape(metrics.experiment_id) << ','
      << csvEscape(files.run_id) << ','
      << csvEscape(metrics.execution_mode) << ',';

    // Request lifecycle timestamps.
    if (metrics.has_request_start) {
      files.request_metrics << metrics.request_start_ns;
    }
    files.request_metrics << ',';

    // if (metrics.has_processing_start) {
    //   files.request_metrics << metrics.processing_start_ns;
    // }
    // files.request_metrics << ',';

    // if (metrics.has_processing_finish) {
    //   files.request_metrics << metrics.processing_finish_ns;
    // }
    // files.request_metrics << ',';

    if (metrics.has_request_finish) {
      files.request_metrics << metrics.request_finish_ns;
    }
    files.request_metrics << ',';

    // Action-reported measurements.
    if (metrics.action_reported_processing_time_ms.has_value()) {
      files.request_metrics << *metrics.action_reported_processing_time_ms;
    }
    files.request_metrics << ',';

    if (metrics.image_conversion_time_ms.has_value()) {
      files.request_metrics << *metrics.image_conversion_time_ms;
    }
    files.request_metrics << ',';

    if (metrics.perception_total_execution_time_ms.has_value()) {
      files.request_metrics << *metrics.perception_total_execution_time_ms;
    }
    files.request_metrics << ',';

    // // Durations calculated from lifecycle timestamps.
    // if (metrics.lifecycle_processing_time_ms.has_value()) {
    //   files.request_metrics << *metrics.lifecycle_processing_time_ms;
    // }
    // files.request_metrics << ',';

    if (metrics.end_to_end_time_ms.has_value()) {
      files.request_metrics << *metrics.end_to_end_time_ms;
    }

    files.request_metrics << ',' << statusName(metrics.status) << '\n';
    files.request_metrics.flush();

    if (!files.request_metrics) {
      return writeFailed(
        "Request metrics CSV write failed for experiment " +
        metrics.experiment_id);
    }

    return true;
  } catch (const std::exception & error) {
    return writeFailed(error.what());
  }
}

bool CsvWriter::close()
{
  if (closed_) {
    return close_result_;
  }
  closed_ = true;
  bool success = true;
  for (auto & entry : files_by_experiment_) {
    auto & files = entry.second;
    for (auto *stream : {&files.raw_events, &files.request_metrics}) {
      if (!stream->is_open()) {
        continue;
      }
      stream->flush();
      if (!*stream) {
        writeFailed("Failed to flush CSV file for experiment " + entry.first);
        success = false;
      }
      stream->close();
      if (stream->fail()) {
        writeFailed("Failed to close CSV file for experiment " + entry.first);
        success = false;
      }
    }
  }
  close_result_ = success;
  return close_result_;
}

CsvWriter::RunFiles & CsvWriter::filesFor(const std::string & experiment_id)
{
  const std::string key = experiment_id.empty() ? "unspecified_experiment" : experiment_id;
  const auto found = files_by_experiment_.find(key);
  if (found != files_by_experiment_.end()) {
    return found->second;
  }

  const auto experiment_dir = std::filesystem::path(output_root_) / experimentDirectoryName(key);
  std::filesystem::create_directories(experiment_dir);

  const auto config_path = experiment_dir / "config.yaml";

  if (std::filesystem::exists(config_path) && !std::filesystem::is_regular_file(config_path)) {
    throw std::runtime_error("Configuration path is not a regular file: " + config_path.string());
  }
  if (!std::filesystem::exists(config_path)) {
    std::ofstream config(config_path);
    if (!config) {
      throw std::runtime_error("Unable to create " + config_path.string());
    }
    config << "experiment_id: ";
    writeYamlString(config, key);
    config << '\n';
    config.flush();
    if (!config) {
      throw std::runtime_error("Unable to write " + config_path.string());
    }
    config.close();

    if (config.fail()) {
      throw std::runtime_error("Unable to close " + config_path.string());
    }
  }

  // Create a new directory exclusively; never append to an earlier run.
  std::string actual_run_id = run_id_;
  std::filesystem::path run_dir;
  std::error_code error;

  for (std::size_t suffix = 1;; ++suffix) {
    const auto candidate = suffix ==
      1 ? actual_run_id : actual_run_id + "_" + std::to_string(suffix);
    run_dir = experiment_dir / candidate;
    if (std::filesystem::create_directory(run_dir, error)) {
      actual_run_id = candidate;
      break;
    }
    if (error) {
      throw std::runtime_error("Unable to create run directory " + run_dir.string() + ": " +
        error.message());
    }
  }

  const auto raw_path = run_dir / "raw_events.csv";
  const auto request_path = run_dir / "request_metrics.csv";
  RunFiles files;
  files.run_id = actual_run_id;
  files.raw_events.open(raw_path, std::ios::out | std::ios::app);
  files.request_metrics.open(request_path, std::ios::out | std::ios::app);
  if (!files.raw_events || !files.request_metrics) {
    files.raw_events.close();
    files.request_metrics.close();
    throw std::runtime_error("Unable to open both CSV files under " + run_dir.string());
  }
  files.raw_events << kRawHeader << std::setprecision(std::numeric_limits<double>::max_digits10);

  files.request_metrics << kRequestHeader <<
    std::setprecision(std::numeric_limits<double>::max_digits10);

  files.raw_events.flush();
  files.request_metrics.flush();

  if (!files.raw_events || !files.request_metrics) {
    files.raw_events.close();
    files.request_metrics.close();
    throw std::runtime_error("Unable to write CSV headers under " + run_dir.string());
  }
  return files_by_experiment_.emplace(key, std::move(files)).first->second;
}

std::string CsvWriter::csvEscape(const std::string & value)
{
  std::string escaped = "\"";
  for (const char character : value) {
    if (character == '"') {
      escaped += '"';
    }
    escaped += character;
  }
  escaped += '"';
  return escaped;
}

std::string CsvWriter::safePathComponent(const std::string & value)
{
  std::string result;
  result.reserve(value.size());
  for (const unsigned char character : value) {
    const bool ascii_alphanumeric = (character >= 'a' && character <= 'z') ||
      (character >= 'A' && character <= 'Z') || (character >= '0' && character <= '9');

    result +=
      (
      (ascii_alphanumeric || character == '-' || character == '_' || character == '.') ?
      static_cast<char>(character) : '_'
      );
  }
  return
    (result.empty() || result == "." || result == "..") ?
    "unspecified" : result;
}

std::string CsvWriter::experimentDirectoryName(const std::string & experiment_id)
{
  // Stable FNV-1a hash distinguishes IDs that sanitize to the same readable slug.
  std::uint64_t hash = 14695981039346656037ULL;
  for (const unsigned char byte : experiment_id) {
    hash ^= byte;
    hash *= 1099511628211ULL;
  }
  std::ostringstream result;
  auto slug = safePathComponent(experiment_id);
  if (slug.size() > 48) {
    slug.resize(48);
  }
  result << slug << '_' << std::hex << std::setw(16) << std::setfill('0') << hash;
  return result.str();
}

const char * CsvWriter::statusName(RequestStatus status)
{
  switch (status) {
    case RequestStatus::NOT_STARTED: return "NOT_STARTED";
    case RequestStatus::PENDING: return "PENDING";
    case RequestStatus::PROCESSING: return "PROCESSING";
    case RequestStatus::AWAITING_RESULT: return "AWAITING_RESULT";
    case RequestStatus::SUCCEEDED: return "SUCCEEDED";
    case RequestStatus::FAILED: return "FAILED";
    case RequestStatus::TIMED_OUT: return "TIMED_OUT";
    case RequestStatus::INVALID: return "INVALID";
  }
  return "UNKNOWN";
}

bool CsvWriter::writeFailed(const std::string & message)
{
  std::cerr << "[csv_writer] " << message << '\n';
  return false;
}
