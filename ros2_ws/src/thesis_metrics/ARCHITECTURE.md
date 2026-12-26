# `thesis_metrics`

## Role and data flow

This package subscribes to `/metrics/events`, validates and deduplicates incoming `thesis_interfaces/MetricEvent` messages, queues accepted events, and writes experiment-scoped CSV files on a worker thread. Lifecycle events also feed a ROS-independent `MetricsCalculator` from the sibling `metrics_algorithm` source folder.

## C++ files

- `src/main.cpp`: initializes ROS, creates `MetricsNode`, spins it, then shuts ROS down.
- `src/metrics_node.cpp`: configures the subscription and CSV writer; validates event IDs, timestamps and measurements; bounds the queue and deduplication window; processes the queue; tracks request lifecycle transitions and measurements; writes raw events and request summaries; flushes active request state during orderly shutdown.
- `src/csv_writer.cpp`: creates a unique run directory per experiment, writes `raw_events.csv`, `request_metrics.csv`, and `config.yaml`, escapes CSV/YAML values, sanitizes directory names, and reports write/close failures.
- `src/metrics_node_old.cpp`: earlier implementation of the node. It is not listed in this package's CMake target and is not built. Use `metrics_node.cpp` as the active implementation.

## Supporting source

`include/metrics_node.hpp` declares the queue, subscription, counters, worker and calculator ownership. `include/csv_writer.hpp` defines the persistence interface. CMake compiles `../metrics_algorithm/src/metrics_calc_algo.cpp` into a static helper library and links it with the active executable.

Raw events retain accepted measurements, including metrics outside the lifecycle calculator's supported summary set. The current request-summary CSV records request start/finish, action-reported processing, conversion, total perception time, end-to-end time, mode and status. Lifecycle-derived processing time is calculated by the algorithm but is currently not emitted as a CSV column.
