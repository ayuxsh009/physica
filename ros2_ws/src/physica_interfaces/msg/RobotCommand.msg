# A velocity command from one control source. Consumed by motion_controller (arbitration).
uint8 SOURCE_MANUAL=0
uint8 SOURCE_AUTONOMY=1
uint8 SOURCE_EXTERNAL=2

std_msgs/Header header          # frame + ROS time
uint64 command_id               # monotonically increasing per source
uint64 sent_monotonic_ns        # CLOCK_MONOTONIC at publish (latency benchmarking, same host only)
uint8 source
float64 linear_x                # m/s
float64 angular_z               # rad/s
uint8 priority                  # 0..255, used for tie-breaking within a source
float32 ttl_s                   # command validity; stale after header.stamp + ttl
