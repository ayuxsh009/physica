# Physica benchmark report

Run: 2026-11-24T19:10:28 · mode: full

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
| fastrtps_reliable | 0.00 | 0.447 | 0.684 | 1.033 |
| fastrtps_best_effort | 0.00 | 0.397 | 0.610 | 0.929 |
| cyclonedds_reliable | 0.00 | 0.331 | 0.660 | 0.852 |
| cyclonedds_best_effort | 0.00 | 0.362 | 0.675 | 0.881 |

## Plots

![s8_qos_dds.png](s8_qos_dds.png)
