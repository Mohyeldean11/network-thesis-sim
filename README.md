# ROS 2 implementation architecture

This repository contains a network-aware perception experiment pipeline, its reusable algorithms and interfaces, a synthetic camera source, and a separate Raspbot mission controller. Package-level `ARCHITECTURE.md` files in each `ros2_ws/src` folder describe each C++ file and the component-specific details.

## System overview

```mermaid
flowchart LR
  Camera[thesis_sensor\n/camera/image_raw] --> Placement[thesis_placement\nrequest orchestration]
  Placement -->|GetResourceSnapshot| Resources[thesis_resource_gathering\nresource service]
  Resources --> Collector[resource_gathering_algorithm]
  Placement -->|RunPerception LOCAL| Local[thesis_perception_local]
  Placement -->|RunPerception EDGE| Edge[thesis_perception_edge]
  Local --> Perception[perception_algorithm\nOpenCV Canny pipeline]
  Edge --> Perception
  Placement -->|MetricEvent /metrics/events| Metrics[thesis_metrics]
  Metrics --> Calculator[metrics_algorithm]
  Metrics --> CSV[experiment CSV outputs]
  Interfaces[thesis_interfaces] -. contracts .-> Placement
  Interfaces -. contracts .-> Resources
  Interfaces -. contracts .-> Local
  Interfaces -. contracts .-> Edge
  Interfaces -. contracts .-> Metrics
```

The camera feeds placement. Placement assigns a request ID, emits lifecycle and image events, obtains a resource snapshot, and sends the image through a `RunPerception` action. A perception server checks its target mode, converts the ROS image and runs the shared OpenCV implementation. Placement publishes action measurements and terminal status. Metrics validates, deduplicates, queues and persists the stream while calculating lifecycle timings.

## Deployment topology

The intended physical deployment places `thesis_perception_edge` on the edge PC. All remaining ROS nodes run on the Raspberry Pi 8 mounted on the robot: camera/sensor input, placement, local perception, resource gathering, metrics, and the separate Raspbot mission controller. The `thesis_sensor` node shown here is a synthetic camera source for development; replace it with the robot's camera publisher when using a physical camera.

```mermaid
flowchart LR
  subgraph Robot[Robot — Raspberry Pi 8]
    Camera[Camera input\nphysical camera or thesis_sensor]
    Placement[thesis_placement]
    Local[thesis_perception_local]
    Resources[thesis_resource_gathering]
    Metrics[thesis_metrics]
    Raspbot[raspbot_v2_cpp\nmission controller]
    Camera -->|image| Placement
    Placement -->|local action| Local
    Placement -->|snapshot service| Resources
    Placement -->|metric events| Metrics
  end
  subgraph EdgePC[Edge PC]
    Edge[thesis_perception_edge]
  end
  Placement <-->|RunPerception action and result| Edge
  Interfaces[thesis_interfaces] -. shared ROS contracts .-> Placement
  Interfaces -. shared ROS contracts .-> Local
  Interfaces -. shared ROS contracts .-> Edge
  Interfaces -. shared ROS contracts .-> Resources
  Interfaces -. shared ROS contracts .-> Metrics
```

ROS 2 discovery and action/service traffic cross the robot-to-edge network. Both hosts need compatible ROS 2 distributions, interface builds, ROS domain settings, and network/middleware configuration. The two perception action servers use the same action name, so configure namespaces or remappings so the local and edge endpoints remain distinct.

## High-level design

The project is organized into four cooperating layers:

1. **Input and orchestration on the robot:** camera images arrive at `thesis_placement`, which owns request IDs, lifecycle state, resource queries, target selection, and action dispatch. It currently alternates EDGE and LOCAL as a baseline.
2. **Perception execution:** the local server runs on the robot and the edge server runs on the edge PC. Both implement the same `RunPerception` contract and call the shared OpenCV Canny algorithm. Results include conversion, processing and total execution times plus edge statistics.
3. **Resource and experiment data on the robot:** `thesis_resource_gathering` serves the robot's CPU/RAM and ping-derived network snapshot. `thesis_metrics` validates and persists placement events, lifecycle transitions, and result measurements to per-experiment CSV files.
4. **Shared contracts and reusable code:** `thesis_interfaces` defines ROS messages, service, and action contracts. Algorithm folders provide reusable C++ source compiled into their corresponding ROS nodes. `raspbot_v2_cpp` is a separate robot mission controller and does not currently feed into the placement pipeline.

The `placement_algorithm` implements a network-aware latency comparison, but the active placement node does not yet invoke it. The architecture therefore has a resource-aware policy component available for integration while current execution uses the alternating baseline.

## Per-request sequence

```mermaid
sequenceDiagram
  autonumber
  participant Cam as Camera input (robot)
  participant Place as Placement (robot)
  participant Res as Resource service (robot)
  participant Local as Local perception (robot)
  participant Edge as Edge perception (edge PC)
  participant Metrics as Metrics collector (robot)
  participant Files as Experiment CSV files (robot)

  Cam->>Place: Publish Image on /camera/image_raw
  Place->>Metrics: REQUEST_STARTED and IMAGE_RECEIVED events
  Place->>Res: GetResourceSnapshot request
  Res-->>Place: ResourceSnapshot response
  Place->>Metrics: RESOURCE_SNAPSHOT_RECEIVED measurements
  Note over Place: Choose current alternating baseline target
  alt target is LOCAL
    Place->>Local: RunPerception goal (image, task_id, LOCAL)
    Local->>Local: Convert image and run OpenCV Canny
    Local-->>Place: Result and timing measurements
  else target is EDGE
    Place->>Edge: RunPerception goal over ROS 2 (image, task_id, EDGE)
    Edge->>Edge: Convert image and run OpenCV Canny
    Edge-->>Place: Result and timing measurements over ROS 2
  end
  Place->>Metrics: Perception measurements and terminal request event
  Metrics->>Metrics: Validate, deduplicate, update lifecycle metrics
  Metrics->>Files: Append raw event and request summary CSV rows
```

## Components

| Folder | Responsibility | Build status |
|---|---|---|
| `thesis_interfaces` | Shared action, service and messages | ROS 2 interface package |
| `thesis_sensor` | Synthetic image publisher | ROS 2 package |
| `thesis_placement` | Request orchestration, snapshot request and action dispatch | ROS 2 package |
| `thesis_perception_local` | Local perception action server | ROS 2 package |
| `thesis_perception_edge` | Edge perception action server | ROS 2 package |
| `thesis_resource_gathering` | Snapshot service adapter | ROS 2 package |
| `thesis_metrics` | Event validation, lifecycle calculation and CSV persistence | ROS 2 package |
| `perception_algorithm` | Shared OpenCV Canny implementation | Source linked into both perception nodes |
| `placement_algorithm` | Threshold-based latency placement policy | Source linked into placement; currently not called by active node |
| `metrics_algorithm` | ROS-independent lifecycle calculator | Source linked into metrics node |
| `resource_gathering_algorithm` | Linux CPU/RAM/temperature/network sampler | Source linked into resource node |
| `raspbot_v2_cpp` | I2C driver and separate A-B-A mission | Independent ROS 2 package |

## Important implementation state

- Placement currently gathers resource snapshots but selects EDGE/LOCAL with an alternating baseline. The threshold-based `Placement_Algorithm` exists and is compiled, but the active node does not use it yet.
- Resource collection currently reports robot host and ping-derived network data. Edge CPU/RAM telemetry and measured bandwidth are not implemented. Consumers should honor metric validity flags.
- The local and edge action servers both use `run_perception`. For multi-host or combined launches, use ROS namespaces/remapping to distinguish them.
- Older source variants remain in `thesis_metrics`, `thesis_placement`, and `resource_gathering_algorithm`. Their package CMake files do not build them. The active files are called out in each component document.
- `raspbot_v2_cpp` is a separate mission application and does not currently consume the image/action/metric pipeline. Its marker and information topics need an external perception adapter.

## Interfaces and main topics

| Interface | Producer / server | Consumer / client | Purpose |
|---|---|---|---|
| `/camera/image_raw` (`sensor_msgs/Image`) | `thesis_sensor` | `thesis_placement` | Image input |
| `run_perception` (`RunPerception` action) | local and edge perception nodes | placement | Execute image processing at selected target |
| `/get_resource_snapshot` (`GetResourceSnapshot` service) | `thesis_resource_gathering` | placement | Fetch current resource snapshot |
| `/metrics/events` (`MetricEvent`) | placement | metrics | Persist lifecycle and metric events |
| Mission topics | configured `raspbot_v2_cpp` node | external perception adapter | Marker, extracted information, mission state/result |

The custom schemas are defined in `thesis_interfaces`; names and topic values can be remapped/configured in ROS as supported by each node.

## Build

From the repository root, source the installed ROS 2 distribution and build the colcon workspace:

```bash
source /opt/ros/<distribution>/setup.bash
cd ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build
source install/setup.bash
```

The source-only algorithm directories are not independent colcon packages; their `.cpp` files are compiled by the ROS packages listed above. `raspbot_v2_cpp` additionally requires Linux I2C headers and hardware access for live motor operation. See its package README before enabling movement.

`ResourceSnapshot.msg` uses `std_msgs/Header`; the current `thesis_interfaces` build metadata does not explicitly declare `std_msgs` as an interface-generation dependency. If ROSIDL cannot resolve that type during the build, add `std_msgs` to the package's CMake and package manifest dependencies.

## Typical pipeline launch order

Start the resource service, metrics collector, one or both perception action servers, placement, then a camera source. Example executable names from the package CMake files are:

```bash
ros2 run thesis_resource_gathering resource_gathering_node
ros2 run thesis_metrics thesis_metrics_node
ros2 run thesis_perception_local perception_local_node
ros2 run thesis_perception_edge perception_edge_node
ros2 run thesis_placement placement_node
ros2 run thesis_sensor camera_node
```

Run the local and edge action nodes with distinct namespaces/remappings where they can discover each other in one ROS graph. The metrics node accepts `output_root` as a ROS parameter; placement accepts `experiment_id`. Exact experiment IDs should be consistent across publishers.

## Metrics output

The metrics node creates an experiment directory under its configured output root and a unique run subdirectory containing `raw_events.csv` and `request_metrics.csv`; it also writes experiment metadata in `config.yaml`. Raw events preserve accepted event records. Request summaries contain status, timestamps and selected action measurements. The calculator requires compatible timestamp clock domains for valid duration calculations.
