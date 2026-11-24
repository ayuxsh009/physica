# Physica Benchmarks

Official run (raw JSON/CSV/plots): `benchmarks/official/2026-11-24_main/` (S1–S7) plus two S8
runs (`2026-11-24_s8_run1`, `_run2`). Reproduce with
`scripts/ros_shell.sh python3 benchmarks/run_benchmarks.py` (~8 min; `--quick` for ~2 min).

**Environment:** AMD Ryzen 7 4800H (8C/16T), Fedora 44 kernel 7.1.8, ROS 2 Jazzy in an Ubuntu
24.04 podman container (host networking), Python 3.12.3, default RMW FastDDS. Single host,
`CLOCK_MONOTONIC`. No simulator running during S1–S8 (this measures the software stack, not
Gazebo). Nothing else ran during the official run (isolated `ROS_DOMAIN_ID`). Linux is not a
real-time OS: these are measured distributions on this machine, not guarantees.

## Summary

| # | Scenario | Result (p50 / p99 unless noted) |
|---|---|---|
| S1 | Python → C++ `RobotCommand` one-way latency | 0.12–0.45 ms / 0.26–0.67 ms, **0 % loss** at 10–1000 Hz |
| S2 | Max-rate burst (reliable, KEEP_LAST 100) | offered 12.9 k msg/s, delivered 3.8 k msg/s, **70 % dropped** |
| S3 | `motion_controller` 50 Hz loop | 50.000 Hz; jitter mean 0.015 ms, p99 0.08 ms, max 0.38 ms idle / 0.69 ms under 16 busy processes; 0 overruns |
| S4 | SDK ↔ gateway TCP ECHO round trip (n = 2000) | 0.083 / 0.161 ms idle; 0.108 / 0.151 ms under load |
| S5 | UDP telemetry (10 Hz, 30 s) | 300/300 received, 0 % loss, inter-arrival 100.0 / 100.4 ms |
| S6 | E-stop → first zero wheel command (n = 20 each) | ROS service 1.45 / 2.38 ms; network ESTOP 1.65 / 2.18 ms |
| S7 | SDK MOVE → first non-zero wheel command (n = 50) | 9.4 / 21.4 ms (min 1.3 ms) |
| S8 | DDS × reliability at 100 Hz | all four configurations 0.28–0.46 ms p50, 0 % loss; see note |

## S1 Command latency

| rate | sent | loss | one-way p50 | p95 | p99 | max | RTT p50 |
|---|---|---|---|---|---|---|---|
| 10 Hz | 100 | 0 % | 0.418 | 0.591 | 0.669 | 0.749 | 0.990 |
| 100 Hz | 1000 | 0 % | 0.449 | 0.617 | 0.649 | 0.915 | 1.003 |
| 500 Hz | 5000 | 0 % | 0.209 | 0.471 | 0.512 | 0.797 | 0.508 |
| 1000 Hz | 10000 | 0 % | 0.122 | 0.193 | 0.258 | 0.548 | 0.330 |

All in ms. Latency *drops* as the rate rises: at low rates threads sleep between messages and
each message pays the wake-up cost (scheduler / CPU frequency); at 1 kHz the executor threads
stay hot.

![S1](images/benchmarks/s1_latency_cdf.png)

## S2 Throughput

A tight publish loop offered 12.9 k msg/s; the Python-subscriber side delivered 3.8 k msg/s and
70 % were dropped. With `KEEP_LAST(100)` a reliable publisher overwrites its history when the
reader falls behind, so "reliable" is not "lossless" under overload. Commands in Physica are
50 Hz, ~250× below this limit. The bottleneck is the Python (rclpy) end of the loop.

## S3 Control loop

| condition | freq | jitter mean | jitter p99 | jitter max | exec mean | overruns |
|---|---|---|---|---|---|---|
| idle | 50.000 Hz | 0.015 ms | 0.076 ms | 0.383 ms | 0.109 ms | 0 |
| 16 busy processes | 50.000 Hz | 0.010 ms | 0.086 ms | 0.687 ms | 0.099 ms | 0 |

The worst period error stays below 0.7 ms (3.5 % of the 20 ms period) even with every core
busy: the loop thread sleeps most of the time and CFS wakes sleepers promptly. Not tested:
memory pressure, I/O load, or a hard real-time kernel.

![S3](images/benchmarks/s3_loop_jitter.png)

## S4 / S5 Network

TCP round trip through the C++ gateway's `poll()` thread: p50 0.083 ms, max 0.25 ms over 2000
echoes; CPU load changes it by ~25 µs. UDP telemetry on localhost: no loss, no reordering,
period jitter ±1 ms. Not measured: real networks (loss/delay emulation with `tc netem` was a
stretch goal and was not done).

![S4](images/benchmarks/s4_tcp_rtt_cdf.png)

## S6 / S7 Actuation latency

E-stop latency is ~1.5 ms because `safety_controller` acts inside the service/frame handler and
`diff_drive_driver` republishes as soon as the safe command arrives. Before that change
(timer-driven stages) it was a constant ~19 ms. S7 (MOVE → wheels) is dominated by
`motion_controller`'s fixed 50 Hz sampling: uniformly 0–20 ms of waiting plus ~1.5 ms of
transport, which matches p50 9.4 ms / max 21.4 ms.

![S6/S7](images/benchmarks/s6_s7_actuation.png)

## S8 DDS vendor × reliability (100 Hz, 10 s each)

| configuration | run 1 p50 / p99 | run 2 p50 / p99 | loss |
|---|---|---|---|
| FastDDS reliable | 0.458 / 0.683 | 0.447 / 0.684 | 0 % |
| FastDDS best effort | 0.432 / **220.0** | 0.397 / 0.610 | 0 % |
| CycloneDDS reliable | 0.280 / 0.601 | 0.331 / 0.660 | 0 % |
| CycloneDDS best effort | 0.340 / 0.666 | 0.362 / 0.675 | 0 % |

On a single host, vendor and reliability make little difference (≤ 0.2 ms). Run 1 of FastDDS
best effort had a burst of delayed samples (max 319 ms, > 1 % of samples); it did not reproduce
in run 2 and was not investigated further. The cause is unknown; treat tail latency as
run-dependent. S8's probes use their own topics so the stack's probe cannot answer.

![S8](images/benchmarks/s8_qos_dds.png)

## Method notes and pitfalls found

* The SDK client runs in a separate process. Running it inside the benchmark process (which also
  spins an rclpy executor) produced fake multi-second "network" gaps and heartbeat timeouts
  caused by GIL contention.
* CPU load uses `spawn`ed processes; forking a process with live DDS threads is unsafe.
* One early full run overlapped with a test on the same `ROS_DOMAIN_ID` and was discarded.
* E-stop trials add a random 0–20 ms delay before triggering so they are not phase-locked to
  the 50 Hz loops.
