std_msgs/Header header

# Robot resources (RPi)
float32 robot_cpu_usage
float32 robot_ram_usage
uint64 robot_available_ram
bool robot_metrics_valid

# Edge resources (Edge PC)
float32 edge_cpu_usage
float32 edge_ram_usage
uint64 edge_available_ram

# Network resources
float32 network_rtt_ms
float32 network_bandwidth_mbps
float32 network_packet_loss

# Availability
bool robot_available
bool edge_available

# Measurement validity
bool edge_metrics_valid
bool network_metrics_valid

# Snapshot identification
uint32 sequence_number