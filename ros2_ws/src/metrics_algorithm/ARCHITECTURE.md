# `metrics_algorithm`

## Role

ROS-independent request lifecycle and timing calculator. It is a source-only folder, compiled by `thesis_metrics` into the metrics executable.

## C++ files

- `src/metrics_calc_algo.cpp`: validates and applies request lifecycle transitions keyed by an unambiguous experiment/request composite; stores lifecycle timestamps and execution mode; accepts the three named nonnegative millisecond perception measurements once each; derives processing and end-to-end durations only when required timestamps exist and are ordered.

`include/metrics_calc_algo.hpp` defines event input data, per-request results, lifecycle statuses and duration-validity states. It deliberately has no ROS dependency. Unsupported event types/transitions, duplicate/unknown measurement names, missing IDs and invalid values are rejected by the relevant methods. The metrics node separately retains accepted raw events in CSV.
