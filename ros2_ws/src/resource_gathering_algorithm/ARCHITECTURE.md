# `resource_gathering_algorithm`

## Role

Linux host and network telemetry collection used by `thesis_resource_gathering`. This folder also contains an older synchronous implementation and a standalone console harness; it is source-only rather than an ament package.

## C++ files

- `src/resource_gathering.cpp`: active implementation compiled into `thesis_resource_gathering`. Reads CPU model/core/frequency, temperature, CPU load and RAM data from Linux system files. Network probing runs in a background thread; the latest latency, loss, and availability are mutex-protected, timestamped and rejected when stale. Snapshot collection returns optional values and shuts down the worker cleanly.
- `src/resource_gathering_v1.cpp`: earlier synchronous implementation. It collects similar host statistics but performs a ping probe during each snapshot rather than maintaining a background monitor. It is not compiled by the ROS package and should not be built together with `resource_gathering.cpp`, since both define `ResourceGathering`.
- `src/main.cpp`: console snapshot harness that prints several snapshots and checks invalid target handling. It is not included in the ROS package CMake target; it includes the active `resource_gathering.hpp` API.

`include/resource_gathering.hpp` describes the active data/configuration types and background monitor. `include/resource_gathering_v1.hpp` is the matching header for the older implementation. Ping and Linux proc/sys paths make this collector platform-specific; unavailable readings are represented as `std::optional` rather than inferred from zero.
