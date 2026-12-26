# `thesis_placement`

## Role and data flow

The active `PlacementNode` subscribes to `/camera/image_raw`, creates one request context at a time, publishes lifecycle/measurement events to `/metrics/events`, requests `/get_resource_snapshot`, and then dispatches a `RunPerception` action to either the local or edge server. It currently gathers resource information but still chooses using an alternating EDGE/LOCAL baseline; it does not call the placement algorithm to decide from those measurements.

## C++ files

- `src/main.cpp`: ROS entry point for `PlacementNode`.
- `src/placement_node.cpp`: active ROS orchestration. It validates `experiment_id`, publishes metric events, rejects overlapping images, tracks request/task/image IDs, requests a snapshot asynchronously, publishes available resource values, sends the chosen action goal, captures perception result measurements and publishes success/failure lifecycle events. It handles missing services/servers and action errors by failing and clearing the active request.
- `src/placement_node_old.cpp`: earlier, simpler image subscriber/action-client implementation with alternating target selection and elapsed-time logging; not built.
- `src/placement_node_old_2.cpp`: intermediate metrics-aware placement implementation; not built. It predates the active source's full asynchronous snapshot handling and duplicates much of the active code.

## Related algorithm and interfaces

`../placement_algorithm/src/placement_algorithm.cpp` is compiled into the active target and implements threshold-based network feasibility and estimated local-versus-edge latency. At present it is not invoked by `placement_node.cpp`; the active baseline selection is therefore not resource-aware despite collecting snapshots. The node uses `RunPerception`, `MetricEvent`, and `GetResourceSnapshot` from `thesis_interfaces`.

## Operational details

Only one request is active at a time. The resource service currently reports robot/network readings; edge telemetry and measured bandwidth are not implemented. The action servers share the `run_perception` name, so deployment across hosts needs namespace/remapping. CMake builds only `placement_node` from `main.cpp`, `placement_node.cpp`, and the algorithm source.
