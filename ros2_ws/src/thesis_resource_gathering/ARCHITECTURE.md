# `thesis_resource_gathering`

## Role

This ROS 2 adapter exposes on-demand resource snapshots through `/get_resource_snapshot`. It delegates host and network sampling to the standalone `resource_gathering_algorithm` implementation, then maps available values into the generated `ResourceSnapshot` response.

## C++ files

- `src/main.cpp`: initializes and spins `ResourceGatheringNode`.
- `src/resource_node.cpp`: declares `host_id`, `network_target`, and `ping_count` parameters; constructs the collector; serves `GetResourceSnapshot`; assigns ROS timestamp/frame/sequence; maps robot CPU/RAM, RTT, packet loss and availability; leaves edge telemetry and bandwidth unimplemented and sets their validity flags accordingly.
- `../resource_gathering_algorithm/src/resource_gathering.cpp`: compiled into this ROS executable and performs the actual host/network collection; see that folder's documentation.

## Limitations

`robot_available` is currently set true when the service responds. A defaulted numeric value does not imply a valid measurement: consumers should check the corresponding validity flags. Network availability is based on the collector's ping result. No edge CPU/RAM collector or bandwidth estimator is wired in.
