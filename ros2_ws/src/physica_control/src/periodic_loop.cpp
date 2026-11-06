// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_control/periodic_loop.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace physica_control {

LoopStatsAccumulator::LoopStatsAccumulator(double nominal_period_s, std::size_t window)
    : nominal_s_(nominal_period_s), window_(std::max<std::size_t>(window, 1)) {
  periods_.reserve(window_);
  execs_.reserve(window_);
}

void LoopStatsAccumulator::Add(double period_s, double exec_s) {
  if (periods_.size() < window_) {
    periods_.push_back(period_s);
    execs_.push_back(exec_s);
  } else {
    periods_[next_] = period_s;
    execs_[next_] = exec_s;
  }
  next_ = (next_ + 1) % window_;
  ++total_;
}

LoopStats LoopStatsAccumulator::Compute() const {
  LoopStats s;
  s.nominal_period_ms = nominal_s_ * 1e3;
  s.total_iterations = total_;
  s.overruns = overruns_;
  s.samples = periods_.size();
  if (periods_.empty()) return s;
  std::vector<double> jitter;
  jitter.reserve(periods_.size());
  double sum_p = 0, sum_j = 0, sum_e = 0;
  for (std::size_t i = 0; i < periods_.size(); ++i) {
    const double j = std::abs(periods_[i] - nominal_s_) * 1e3;
    jitter.push_back(j);
    sum_p += periods_[i];
    sum_j += j;
    sum_e += execs_[i];
    s.max_jitter_ms = std::max(s.max_jitter_ms, j);
    s.max_exec_ms = std::max(s.max_exec_ms, execs_[i] * 1e3);
  }
  const double n = static_cast<double>(periods_.size());
  s.mean_period_ms = sum_p / n * 1e3;
  s.frequency_hz = sum_p > 0 ? n / sum_p : 0.0;
  s.mean_jitter_ms = sum_j / n;
  s.mean_exec_ms = sum_e / n * 1e3;
  std::sort(jitter.begin(), jitter.end());
  const auto idx = static_cast<std::size_t>(std::ceil(0.99 * n)) - 1;
  s.p99_jitter_ms = jitter[std::min(idx, jitter.size() - 1)];
  return s;
}

void LoopStatsAccumulator::Reset() {
  periods_.clear();
  execs_.clear();
  next_ = 0;
  total_ = overruns_ = 0;
}

PeriodicLoop::PeriodicLoop(double rate_hz, std::function<void(double)> fn, std::size_t window)
    : period_s_(rate_hz > 0 ? 1.0 / rate_hz : 0.0),
      fn_(std::move(fn)),
      stats_(period_s_, window) {
  if (!(rate_hz > 0.0)) throw std::invalid_argument("rate_hz must be > 0");
}

PeriodicLoop::~PeriodicLoop() { Stop(); }

void PeriodicLoop::Start() {
  if (running_.exchange(true)) return;
  thread_ = std::thread(&PeriodicLoop::Run, this);
}

void PeriodicLoop::Stop() {
  running_ = false;
  if (thread_.joinable()) thread_.join();
}

LoopStats PeriodicLoop::Stats() const {
  std::lock_guard<std::mutex> lk(stats_mutex_);
  return stats_.Compute();
}

void PeriodicLoop::ResetStats() {
  std::lock_guard<std::mutex> lk(stats_mutex_);
  stats_.Reset();
}

void PeriodicLoop::Run() {
  using clock = std::chrono::steady_clock;
  const auto period = std::chrono::duration_cast<clock::duration>(
      std::chrono::duration<double>(period_s_));
  auto next = clock::now() + period;
  auto last_start = clock::now();
  bool first = true;
  while (running_.load()) {
    std::this_thread::sleep_until(next);
    if (!running_.load()) break;
    const auto start = clock::now();
    const double dt = std::chrono::duration<double>(start - last_start).count();
    fn_(first ? period_s_ : dt);
    const auto end = clock::now();
    {
      std::lock_guard<std::mutex> lk(stats_mutex_);
      if (!first) stats_.Add(dt, std::chrono::duration<double>(end - start).count());
      next += period;
      if (end > next) {  // missed the next deadline: resynchronise instead of bursting
        stats_.AddOverrun();
        next = end + period;
      }
    }
    last_start = start;
    first = false;
  }
}

}  // namespace physica_control
