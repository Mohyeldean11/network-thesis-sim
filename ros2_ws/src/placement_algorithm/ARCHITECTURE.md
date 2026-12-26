# `placement_algorithm`

## Role

Standalone C++ policy code for estimating whether a perception image should run locally or on an edge computer. The folder has headers and source only; it is not a standalone colcon package. `thesis_placement` compiles its implementation directly.

## C++ files

- `src/placement_algorithm.cpp`: validates configuration and input measurements; rejects zero image size or invalid RTT, bandwidth, and loss; rejects edge execution when configured network constraints fail; estimates transmission time from bytes and Mbps; compares `RTT + transmission + edge processing` against configured local processing time and returns target, estimates and a textual reason.

`include/placement_algorithm.hpp` defines `Network_Metrics`, `placement_config`, `placement_decision`, and `ExecutionTarget`. This algorithm is currently linked by the placement package but is not called by its active node, which uses an alternating baseline.
