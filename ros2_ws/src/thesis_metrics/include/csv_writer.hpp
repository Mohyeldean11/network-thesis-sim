#ifndef THESIS_METRICS__CSV_WRITER_HPP_
#define THESIS_METRICS__CSV_WRITER_HPP_

#include "metrics_calc_algo.hpp"

#include <fstream>
#include <cstdint>
#include <string>
#include <unordered_map>

class CsvWriter
{
public:
  CsvWriter(std::string output_root, std::string run_id);
  ~CsvWriter();

  CsvWriter(const CsvWriter &) = delete;
  CsvWriter & operator=(const CsvWriter &) = delete;

  bool writeRawEvent(const MetricsEventData & event);
  bool writeRequestMetrics(const RequestMetrics & metrics);
  bool close();

private:
  struct RunFiles
  {
    std::string run_id;
    std::ofstream raw_events;
    std::ofstream request_metrics;
  };

  RunFiles & filesFor(const std::string & experiment_id);
  static std::string csvEscape(const std::string & value);
  static std::string safePathComponent(const std::string & value);
  static std::string experimentDirectoryName(const std::string & experiment_id);
  static const char * statusName(RequestStatus status);
  static bool writeFailed(const std::string & message);

  std::string output_root_;
  std::string run_id_;
  std::unordered_map<std::string, RunFiles> files_by_experiment_;
  bool closed_{false};
  bool close_result_{true};
};

#endif  // THESIS_METRICS__CSV_WRITER_HPP_
