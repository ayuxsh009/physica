// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace physica_control {

struct LoopStats {
  std::uint64_t samples = 0;       // in the current window
  std::uint64_t total_iterations = 0;
  std::uint64_t overruns = 0;      // iterations whose deadline had already passed
  double nominal_period_ms = 0.0;
  double mean_period_ms = 0.0;
  double frequency_hz = 0.0;
  double mean_jitter_ms = 0.0;     // mean |period - nominal|
  double p99_jitter_ms = 0.0;
  double max_jitter_ms = 0.0;
  double mean_exec_ms = 0.0;
  double max_exec_ms = 0.0;
};

// Sliding-window statistics of loop period and execution time. Pure, no threads.
class LoopStatsAccumulator {
 public:
  LoopStatsAccumulator(double nominal_period_s, std::size_t window);
  void Add(double period_s, double exec_s);
  void AddOverrun() { ++overruns_; }
  LoopStats Compute() const;
  void Reset();

 private:
  double nominal_s_;
  std::size_t window_;
  std::vector<double> periods_, execs_;
  std::size_t next_ = 0;
  std::uint64_t total_ = 0, overruns_ = 0;
};

// Runs `fn(dt_s)` at a fixed rate on a dedicated std::thread using
// steady_clock::sleep_until (PLAN.md decision A3). Not real-time: on a general-purpose
// kernel jitter is measured and reported, not bounded.
class PeriodicLoop {
 public:
  PeriodicLoop(double rate_hz, std::function<void(double)> fn, std::size_t window = 1000);
  ~PeriodicLoop();
  PeriodicLoop(const PeriodicLoop&) = delete;
  PeriodicLoop& operator=(const PeriodicLoop&) = delete;

  void Start();
  void Stop();
  bool running() const { return running_.load(); }
  LoopStats Stats() const;
  void ResetStats();

 private:
  void Run();

  double period_s_;
  std::function<void(double)> fn_;
  std::atomic<bool> running_{false};
  std::thread thread_;
  mutable std::mutex stats_mutex_;
  LoopStatsAccumulator stats_;
};

}  // namespace physica_control
