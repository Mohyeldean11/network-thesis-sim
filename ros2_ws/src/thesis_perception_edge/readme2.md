# Distributed ROS 2 Deployment and Fast DDS Communication
## Master Thesis — Implementation and Validation Report

**Date:** 26 December 2026  
**Platform:** ROS 2 Jazzy  
**Middleware:** Fast DDS (`rmw_fastrtps_cpp`)  
**Deployment:** Docker containers on Raspberry Pi 5 and Edge PC

---

# 1. Objective

The objective of this implementation phase was to deploy the thesis robotic perception system across two physically separate computing platforms:

- **Raspberry Pi 5:** Robot-side processing, resource monitoring, placement decisions, and experiment metrics.
- **Edge PC:** Remote perception execution.

The two platforms needed to communicate through ROS 2 while avoiding the multicast discovery problem encountered with the existing Wi-Fi router.

The final goal was to preserve the existing ROS 2 architecture and enable the placement node on the Raspberry Pi to invoke perception remotely on the Edge PC.

# 2. System Architecture

## 2.1 Hardware and network configuration

| Component | Configuration |
|---|---|
| Robot computer | Raspberry Pi 5 |
| Edge computer | Linux PC |
| RPi5 IP address | `192.168.0.2` |
| Edge PC IP address | `192.168.0.3` |
| Network | Vodafone Wi-Fi |
| Wi-Fi band | 5 GHz |
| ROS distribution | Jazzy |
| Docker base image | `ros:jazzy-ros-base-noble` |

Both computers were connected to the same local network.

Basic IP connectivity was verified using ping in both directions.

## 2.2 Docker deployment

ROS 2 Jazzy was deployed using Docker on both machines.

The same Dockerfile base image was used:

```dockerfile
FROM ros:jazzy-ros-base-noble
```

The images were built natively on each machine:

- Raspberry Pi 5: ARM64 (`aarch64`).
- Edge PC: AMD64 (`x86_64`).

This was important because binaries built for one processor architecture cannot simply be copied and executed on the other.

The containers were configured for host networking to simplify access to the physical network interfaces and avoid additional Docker bridge-network complications.

Container names used during the integration work:

```text
thesis-rpi
thesis-edge
```

## 2.3 Node distribution

The final deployment arrangement was:

**Raspberry Pi 5**

- Camera / sensor input.
- `thesis_placement`.
- `thesis_resource_gathering`.
- `thesis_metrics`.
- `thesis_perception_local`.

**Edge PC**

- `thesis_perception_edge`.

The placement node remains on the Raspberry Pi. It decides whether a perception request executes locally or remotely.

The Edge PC hosts the existing perception action server. No separate Edge resource-gathering node was introduced.

# 3. Initial DDS Communication Problem

## 3.1 Initial configuration

Initially, both machines used:

```bash
ROS_DOMAIN_ID=42
RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

The default Fast DDS discovery mechanism relied on multicast discovery.

Although the two containers could communicate using ordinary IP traffic, ROS 2 nodes running on different machines could not reliably discover each other.

## 3.2 Basic network tests

We verified ordinary connectivity using:

```bash
ping 192.168.0.3
```

from the Raspberry Pi, and:

```bash
ping 192.168.0.2
```

from the Edge PC.

Both worked.

However, successful ping does not establish that multicast traffic is being forwarded.

## 3.3 Multicast testing

We tested multicast locally and between the two computers.

The ROS 2 multicast test command was:

```bash
ros2 multicast send
```

The receiving command was:

```bash
ros2 multicast receive
```

We also created Python UDP multicast sender and receiver scripts to test communication independently of ROS 2.

The multicast address and port used were:

```text
225.0.0.1:49150
```

The Edge PC could transmit multicast packets locally, and the Raspberry Pi could receive multicast locally. However, the multicast traffic did not successfully reach the other physical machine.

Packet captures using `tcpdump` supported this finding.

Example capture command:

```bash
sudo tcpdump -ni wlan0 \
'udp and dst host 225.0.0.1 and dst port 49150'
```

On the Edge PC:

```bash
sudo tcpdump -ni wlp6s0 \
'udp and dst host 225.0.0.1 and dst port 49150'
```

The problem was therefore not simply that ROS 2 was missing or incorrectly installed. The network path was not forwarding the multicast discovery traffic as required.

## 3.4 Router investigation

The Vodafone router was inspected.

The following areas were examined:

- Wi-Fi general settings.
- 2.4 GHz and 5 GHz settings.
- Band steering.
- LAN IPv4 configuration.
- DHCP configuration.
- Firewall settings.

Both computers were moved to the 5 GHz Wi-Fi band.

Nevertheless, multicast discovery between the two machines remained unsuccessful.

We therefore chose an alternative DDS discovery mechanism rather than continuing to depend on router multicast forwarding.

# 4. Solution: Fast DDS Discovery Server

## 4.1 Why Discovery Server was selected

Fast DDS provides a Server-Client discovery mechanism.

Instead of relying on participants discovering one another through multicast, ROS 2 participants register with a central Discovery Server.

The server distributes discovery information between the registered participants.

This was appropriate for our deployment because:

- Both machines can communicate using unicast IP traffic.
- The Edge PC has a stable local IP address.
- The Edge PC is already responsible for remote perception.
- The architecture only requires a known discovery endpoint.
- We wanted to preserve the existing ROS 2 nodes and interfaces.

The Edge PC was selected as the Discovery Server host.

Its address is:

```text
192.168.0.3
```

The selected UDP discovery port was:

```text
11811
```

## 4.2 Verify Fast DDS availability

Inside both containers, we checked the available Fast DDS commands:

```bash
fastdds
```

The command displayed the available subcommands, including:

```text
discovery
shm
xml
```

We then inspected the Discovery Server options:

```bash
fastdds discovery -h
```

The installed version reported:

```text
eProsima Server-Client discovery auxiliary generator tool version 1.0.1
```

The available options included:

- `-i`: Server identifier.
- `-l`: UDP listening address.
- `-p`: UDP port.
- `-t`: TCP listening address.
- `-q`: TCP port.
- `-b`: Backup configuration.
- `-x`: XML configuration file.

This confirmed that the required Discovery Server functionality was available in the ROS 2 Jazzy Docker environment.

## 4.3 Start the Discovery Server

The Discovery Server was started inside the Edge PC container:

```bash
fastdds discovery -i 0 -l 0.0.0.0 -p 11811
```

Explanation:

| Argument | Meaning |
|---|---|
| `discovery` | Starts the Discovery Server |
| `-i 0` | Assigns server identifier 0 |
| `-l 0.0.0.0` | Listens on all IPv4 interfaces |
| `-p 11811` | Uses UDP port 11811 |

The server reported:

```text
### Server is running ###
Participant Type: SERVER
Security: NO
Server ID: 0
Server Addresses: UDPv4:[0.0.0.0]:11811
```

The server was kept running in a dedicated terminal on the Edge PC.

**Important:** The server must be running before the ROS 2 clients are expected to register with it.

## 4.4 Configure ROS 2 clients

Both containers were configured with the same environment variables.

On the Raspberry Pi 5:

```bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DISCOVERY_SERVER=192.168.0.3:11811
```

On the Edge PC:

```bash
export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DISCOVERY_SERVER=192.168.0.3:11811
```

The variables have the following purposes:

**`ROS_DOMAIN_ID=42`**

Places all participating ROS 2 nodes in the same ROS domain.

**`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`**

Selects the Fast DDS ROS Middleware Interface implementation.

**`ROS_DISCOVERY_SERVER=192.168.0.3:11811`**

Configures the ROS 2 participant to use the Discovery Server hosted on the Edge PC.

The same configuration was verified inside both containers.

Expected output:

```text
42
rmw_fastrtps_cpp
192.168.0.3:11811
```

## 4.5 Important terminal configuration detail

Environment variables are inherited by processes started from the terminal in which they are exported.

Exporting them in one terminal does not automatically configure other terminals or already-running ROS 2 processes.

Therefore, the variables must be configured before launching each ROS 2 node.

The workspace must also be sourced:

```bash
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash
```

A reusable environment script can be created in each container:

```bash
cat > /workspace/ros_env.sh <<'EOF'
source /opt/ros/jazzy/setup.bash
source /workspace/ros2_ws/install/setup.bash

export ROS_DOMAIN_ID=42
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DISCOVERY_SERVER=192.168.0.3:11811
EOF
```

Then:

```bash
source /workspace/ros_env.sh
```

This reduces configuration mistakes when opening multiple terminals.

# 5. Initial Discovery Server Validation

Before launching the actual thesis nodes, a temporary ROS 2 test publisher was used on the Raspberry Pi.

Its purpose was to verify whether a ROS 2 node running in the RPi container could be discovered by the Edge PC container.

The temporary publisher was named:

```text
/dds_test_publisher
```

The Edge PC eventually detected:

```bash
ros2 node list
```

Output:

```text
/dds_test_publisher
```

This was an important first indication that Server-Client discovery was functioning.

However, the temporary publisher tests initially produced inconsistent topic-list results.

We therefore moved on to testing the actual thesis nodes rather than treating the temporary test as sufficient proof.

# 6. ROS 2 Dependencies

Before rebuilding and launching the thesis packages in the new containers, the required computer-vision dependencies were installed.

The following packages were installed in both containers:

```bash
apt-get update

apt-get install -y \
    ros-jazzy-cv-bridge \
    libopencv-dev \
    python3-opencv \
    pkg-config
```

## 6.1 Verify cv_bridge

```bash
source /opt/ros/jazzy/setup.bash

ros2 pkg prefix cv_bridge
```

This verifies that the ROS 2 package is available.

## 6.2 Verify OpenCV C++

```bash
pkg-config --modversion opencv4
```

Check the headers:

```bash
test -f /usr/include/opencv4/opencv2/opencv.hpp \
&& echo "OpenCV C++ headers OK" \
|| echo "OpenCV C++ headers MISSING"
```

## 6.3 Verify Python OpenCV

```bash
python3 -c "import cv2; print(cv2.__version__)"
```

## 6.4 Verify Python cv_bridge

```bash
python3 -c "from cv_bridge import CvBridge; print('cv_bridge OK')"
```

These checks were performed to establish that the image-processing dependencies were available in the new Docker environments.

For reproducible deployment, these dependencies should also be included in the Dockerfile rather than installed only interactively.

# 7. Deployment of the Actual Thesis Nodes

After the Discovery Server was configured and the dependencies were available, we launched the actual thesis system.

## 7.1 Raspberry Pi 5 nodes

The following nodes were launched on the Raspberry Pi 5.

### Resource gathering

```bash
ros2 run thesis_resource_gathering resource_gathering_node
```

The node reported:

```text
Resource gathering service ready.
Host: RPI5, Edge: 192.168.0.3
```

This confirmed successful node initialization.

### Metrics

```bash
ros2 run thesis_metrics thesis_metrics_node
```

The node reported:

```text
Listening on /metrics/events; CSV root: experiments
```

### Placement

```bash
ros2 run thesis_placement placement_node
```

The node reported:

```text
Placement node initialized for experiment 'thesis_run'
```

It also reported initialization of:

- Image subscription.
- Perception action clients.
- Metrics publisher.

### Local perception

The existing local perception component remained on the Raspberry Pi as part of the robot-side processing pipeline.

## 7.2 Edge PC node

The Edge perception package was launched on the Edge PC:

```bash
ros2 run thesis_perception_edge <edge_executable>
```

The actual executable name should be taken from:

```bash
ros2 pkg executables thesis_perception_edge
```

The Edge PC hosted the existing perception action server.

No new Edge resource-monitoring node was introduced.

# 8. Successful Distributed Execution

The final integration test was successful.

The actual thesis system was running with:

- Edge perception node on the Edge PC.
- Placement, resource gathering, metrics and other robot-side nodes on the Raspberry Pi 5.
- Fast DDS Discovery Server running on the Edge PC.
- All participating nodes configured to use the same ROS domain and discovery server.

The screenshot of the resulting experiment data showed successful requests in both execution modes.

## 8.1 Request-level metrics

The generated `request_metrics.csv` contained the following fields:

- `request_id`
- `experiment_id`
- `run_id`
- `execution_mode`
- `request_start_ns`
- `request_finish_ns`
- `action_reported_processing_time_ms`
- `image_conversion_time_ms`
- `perception_total_execution_time_ms`
- `end_to_end_time_ms`
- `status`

The displayed records contained both:

```text
LOCAL
EDGE
```

The requests shown had:

```text
SUCCEEDED
```

This demonstrates that both execution paths completed successfully during the experiment.

## 8.2 Raw event metrics

The generated `raw_events.csv` contained event-level measurements and status records.

The screenshot showed events including:

```text
PLACEMENT_DECIDED
GOAL_ACCEPTED
PERCEPTION_RESULT_RECEIVED
REQUEST_SUCCEEDED
IMAGE_RECEIVED
RESOURCE_SNAPSHOT_RECEIVED
```

This is important because the event log provides more detailed evidence of the execution sequence than the request-level CSV alone.

## 8.3 Remote perception evidence

The raw event data included:

```text
action_reported_processing_time_ms
image_conversion_time_ms
perception_total_execution_time_ms
edge_density
processed_image_width
processed_image_height
edge_pixel_count
placement_observed_elapsed_ms
```

The screenshot showed a processed image size of:

```text
640 x 480
```

It also showed the successful reception of remote perception results.

The combination of:

```text
GOAL_ACCEPTED
PERCEPTION_RESULT_RECEIVED
REQUEST_SUCCEEDED
```

provides evidence that the remote action execution path was functioning.

## 8.4 Resource snapshot evidence

The resource-related events included:

```text
RESOURCE_SNAPSHOT_RECEIVED
```

The screenshot showed:

| Resource field | Observed value |
|---|---:|
| `robot_available` | 1 |
| `edge_available` | 1 |
| `robot_metrics_valid` | 1 |
| `edge_metrics_valid` | 0 |
| `network_metrics_valid` | 1 |
| `robot_cpu_usage` | Approximately 6.28% |
| `network_packet_loss` | 0% |

These values are observations from the displayed experiment, not fixed system performance guarantees.

The invalid Edge CPU/RAM telemetry is consistent with the agreed architecture: Edge resource gathering was intentionally excluded.

The robot-side resource snapshot was received by the placement node and recorded in the experiment metrics.

# 9. Final Architecture

The final deployment can be represented as follows:

```text
                   EDGE PC
             192.168.0.3
          Docker: AMD64 / Jazzy
        +-------------------------+
        |                         |
        |  Fast DDS Discovery     |
        |  Server                 |
        |  UDP: 11811             |
        |                         |
        |  Edge Perception        |
        |  Action Server          |
        |                         |
        +------------+------------+
                     |
                     |
             Unicast IP Network
             Fast DDS Discovery
             Server-Client Mode
                     |
                     |
        +------------+------------+
        |                         |
        |  Raspberry Pi 5         |
        |  192.168.0.2            |
        |  Docker: ARM64 / Jazzy  |
        |                         |
        |  Camera / Sensor        |
        |  Placement Node         |
        |  Resource Gathering     |
        |  Metrics Node           |
        |  Local Perception       |
        |                         |
        +-------------------------+
```

The placement node is responsible for selecting the execution target.

The Edge PC provides remote perception through the existing ROS 2 action interface.

The resource-gathering component provides the robot-side measurements used by the placement system.

The metrics node records request-level and event-level experiment data.

# 10. Troubleshooting Lessons

Several important lessons were learned during this integration.

### 10.1 IP connectivity is not DDS connectivity

Successful ping does not guarantee that ROS 2 multicast discovery works.

### 10.2 Multicast and Discovery Server are different discovery approaches

The initial multicast tests failed across the two physical machines.

Fast DDS Discovery Server provided an alternative based on a known unicast server endpoint.

### 10.3 The server must remain available

The Discovery Server was run in a dedicated Edge PC terminal.

Restarting it while ROS 2 nodes were running could interrupt discovery and should be avoided during normal experiments.

### 10.4 Environment consistency matters

Every ROS 2 process must use the intended:

```text
ROS_DOMAIN_ID
RMW_IMPLEMENTATION
ROS_DISCOVERY_SERVER
```

A mismatch can produce confusing results.

### 10.5 Node discovery alone is not sufficient

Seeing a node in:

```bash
ros2 node list
```

does not prove that its publishers, subscribers, services and actions are working.

Actual topic, service and action execution must be tested.

### 10.6 Validate using real application nodes

The final and most valuable validation came from launching the actual thesis nodes and inspecting their experiment CSV files.

The successful local and Edge requests provided much stronger evidence than a temporary dummy publisher.

# 11. Current Status

| Component | Status |
|---|---|
| ROS 2 Jazzy in Docker | Operational |
| RPi5 ARM64 container | Operational |
| Edge PC AMD64 container | Operational |
| cv_bridge installation | Installed and tested |
| OpenCV installation | Installed and tested |
| Fast DDS Discovery Server | Operational |
| Cross-machine ROS 2 discovery | Operational |
| Local perception execution | Successful |
| Edge perception execution | Successful |
| Resource snapshot integration | Successful |
| Metrics event logging | Successful |
| Request-level CSV logging | Successful |
| Alternating LOCAL/EDGE baseline | Successful |

# 12. Remaining Work

The successful distributed deployment is an integration milestone, not the completion of the thesis.

The following work remains.

## 12.1 Deployment hardening

- Include all dependencies in the Dockerfiles.
- Make the Discovery Server startup reproducible.
- Ensure all containers use the correct environment variables.
- Test behavior after container restarts.
- Test behavior after network interruption and recovery.
- Record the exact software and package versions.

## 12.2 Resource-aware adaptive placement

The current successful experiment demonstrates the alternating LOCAL/EDGE baseline.

The next stage is to use the collected resource and network information as inputs to the agreed offline-trained Decision Tree.

The placement policy will select:

```text
LOCAL
or
EDGE
```

based on the current system conditions.

The resource-gathering component will remain responsible for collecting measurements, while the placement component will remain responsible for making the decision.

## 12.3 Experimental evaluation

Future experiments should compare:

- Local-only execution.
- Edge-only execution.
- Existing alternating baseline.
- Resource-aware adaptive placement.

Evaluation should include:

- End-to-end latency.
- Perception processing time.
- Image conversion time.
- Network RTT and packet loss.
- Robot CPU and RAM utilization.
- Success and failure rates.
- Placement decisions and their outcomes.

## 12.4 Thesis documentation

The deployment and integration work should be included in the implementation chapter.

The Fast DDS configuration and the multicast troubleshooting should also be documented as an engineering design decision.

The experimental results should be discussed separately from the implementation description.

# 13. Conclusion

A distributed ROS 2 Jazzy deployment was successfully established across a Raspberry Pi 5 and an Edge PC using Docker.

The initial multicast-based discovery approach did not work across the two machines on the available Wi-Fi network. Fast DDS Discovery Server was therefore configured on the Edge PC using UDP port 11811.

Both machines were configured with the same ROS domain, Fast DDS RMW implementation and Discovery Server address.

After dependency installation and node deployment, the actual thesis system operated across the two machines.

The placement node on the Raspberry Pi successfully used both local and remote perception execution paths. Resource snapshots were received, and the metrics system recorded successful request-level and event-level data.

This establishes the distributed execution infrastructure required for the next stage: resource-aware adaptive placement using an offline-trained Decision Tree.

**Milestone achieved: Distributed ROS 2 execution across the Raspberry Pi 5 and Edge PC.**