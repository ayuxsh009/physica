# Physica benchmark report

Run: 2026-11-24T19:05:01 · mode: full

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

## S1 Command latency (Python publisher -> C++ latency_probe)

| rate | sent | loss % | one-way p50 | p95 | p99 | max | RTT p50 | RTT p99 |
|---|---|---|---|---|---|---|---|---|
| 10hz | 100 | 0.00 | 0.418 | 0.591 | 0.669 | 0.749 | 0.990 | 1.355 |
| 100hz | 1000 | 0.00 | 0.449 | 0.617 | 0.649 | 0.915 | 1.003 | 1.463 |
| 500hz | 5000 | 0.00 | 0.209 | 0.471 | 0.512 | 0.797 | 0.508 | 1.177 |
| 1000hz | 10000 | 0.00 | 0.122 | 0.193 | 0.258 | 0.548 | 0.330 | 0.546 |

All values in ms.

## S2 Throughput (burst, reliable, depth 100)

Offered 12914 msg/s, delivered 3839 msg/s, loss 70.27%, one-way p99 under burst 2.698 ms.

## S3 Control loop timing (motion_controller, 50 Hz, std::thread + sleep_until)

| condition | freq mean (Hz) | jitter mean (ms) | jitter p99 (ms) | jitter max (ms) | exec mean (ms) | overruns |
|---|---|---|---|---|---|---|
| idle | 50.000 | 0.015 | 0.076 | 0.383 | 0.109 | 0 |
| 16 busy processes | 50.000 | 0.010 | 0.086 | 0.687 | 0.099 | 0 |

Jitter = |actual period - 20 ms|. Mean per 1 s window averaged; p99 and max are the worst
values seen in any window of the run (PerformanceMetrics, 1000-sample sliding window).

## S4 TCP round trip (SDK ECHO through the C++ gateway)

| condition | n | p50 | p95 | p99 | max |
|---|---|---|---|---|---|
| idle | 2000 | 0.083 | 0.107 | 0.161 | 0.245 |
| CPU load | 2000 | 0.108 | 0.129 | 0.151 | 0.253 |

## S5 UDP telemetry (10 Hz, localhost)

Received 300/300 (loss 0.00%), duplicates 0, out-of-order 0. Inter-arrival p50 99.995 ms, p99 100.443 ms (nominal 100 ms).

## S6 Emergency stop response (trigger -> first zero wheel command)

| path | n | p50 | p95 | max |
|---|---|---|---|---|
| ROS service | 20 | 1.455 | 2.127 | 2.381 |
| network ESTOP (SDK) | 20 | 1.652 | 2.164 | 2.179 |

Failures: 0.

## S7 End-to-end command latency (SDK MOVE -> first non-zero wheel command)

n=50, p50 9.395 ms, p95 21.382 ms, p99 21.428 ms, max 21.428 ms. Path: TCP, gateway, motion_controller, safety_controller, diff_drive_driver, each of the three loops at 50 Hz (worst case ~3 x 20 ms of sampling delay).

## S8 QoS / DDS comparison (100 Hz ping)

| configuration | loss % | one-way p50 | p99 | RTT p50 |
|---|---|---|---|---|
| fastrtps_reliable | error: Command '['ros2', 'run', 'physica_benchmark', 'latency_probe', '--ros-args', '-r', '__node:=latency_probe_alt', '-p', 'reliable:=true']' timed out after 5 seconds | | | |
| fastrtps_best_effort | error: Command '['ros2', 'run', 'physica_benchmark', 'latency_probe', '--ros-args', '-r', '__node:=latency_probe_alt', '-p', 'reliable:=false']' timed out after 5 seconds | | | |
| cyclonedds_reliable | error: Command '['ros2', 'run', 'physica_benchmark', 'latency_probe', '--ros-args', '-r', '__node:=latency_probe_alt', '-p', 'reliable:=true']' timed out after 5 seconds | | | |
| cyclonedds_best_effort | error: Command '['ros2', 'run', 'physica_benchmark', 'latency_probe', '--ros-args', '-r', '__node:=latency_probe_alt', '-p', 'reliable:=false']' timed out after 5 seconds | | | |

## Plots

![s1_latency_cdf.png](s1_latency_cdf.png)
![s3_loop_jitter.png](s3_loop_jitter.png)
![s4_tcp_rtt_cdf.png](s4_tcp_rtt_cdf.png)
![s6_s7_actuation.png](s6_s7_actuation.png)
