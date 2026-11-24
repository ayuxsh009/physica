# Physica benchmark report

Run: 2026-11-24T19:09:24 · mode: full

## Environment

- **cpu**: AMD Ryzen 7 4800H with Radeon Graphics
- **logical_cpus**: 16
- **kernel**: 7.1.8-200.fc44.x86_64
- **python**: 3.12.3
- **ros_distro**: jazzy
- **default_rmw**: rmw_fastrtps_cpp
- **container**: yes (podman, ros:jazzy-ros-base + deps)

> Single host, CLOCK_MONOTONIC. No simulator running. Not a real-time OS: numbers are
> distributions measured on this machine, not guarantees.

## S8 QoS / DDS comparison (100 Hz ping)

| configuration | loss % | one-way p50 | p99 | RTT p50 |
|---|---|---|---|---|
| fastrtps_reliable | 0.00 | 0.458 | 0.683 | 1.086 |
| fastrtps_best_effort | 0.00 | 0.432 | 220.041 | 1.009 |
| cyclonedds_reliable | 0.00 | 0.280 | 0.601 | 0.728 |
| cyclonedds_best_effort | 0.00 | 0.340 | 0.666 | 0.863 |

## Plots

![s8_qos_dds.png](s8_qos_dds.png)
