// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>

#include "physica_control/periodic_loop.hpp"

using namespace physica_control;

TEST(LoopStats, ExactPeriods) {
  LoopStatsAccumulator acc(0.01, 100);
  for (int i = 0; i < 10; ++i) acc.Add(0.01, 0.001);
  auto s = acc.Compute();
  EXPECT_EQ(s.samples, 10u);
  EXPECT_NEAR(s.frequency_hz, 100.0, 1e-9);
  EXPECT_NEAR(s.mean_jitter_ms, 0.0, 1e-9);
  EXPECT_NEAR(s.mean_exec_ms, 1.0, 1e-9);
}

TEST(LoopStats, JitterComputed) {
  LoopStatsAccumulator acc(0.01, 100);
  acc.Add(0.011, 0.0);
  acc.Add(0.009, 0.0);
  acc.Add(0.013, 0.0);
  auto s = acc.Compute();
  EXPECT_NEAR(s.mean_jitter_ms, (1 + 1 + 3) / 3.0, 1e-9);
  EXPECT_NEAR(s.max_jitter_ms, 3.0, 1e-9);
  EXPECT_NEAR(s.p99_jitter_ms, 3.0, 1e-9);
}

TEST(LoopStats, WindowSlides) {
  LoopStatsAccumulator acc(0.01, 2);
  acc.Add(0.02, 0);
  acc.Add(0.01, 0);
  acc.Add(0.01, 0);  // evicts the 0.02 sample
  auto s = acc.Compute();
  EXPECT_EQ(s.samples, 2u);
  EXPECT_EQ(s.total_iterations, 3u);
  EXPECT_NEAR(s.max_jitter_ms, 0.0, 1e-9);
}

TEST(PeriodicLoop, RunsAtRoughlyTheRequestedRate) {
  std::atomic<int> count{0};
  PeriodicLoop loop(200.0, [&](double) { ++count; });
  loop.Start();
  std::this_thread::sleep_for(std::chrono::milliseconds(500));
  loop.Stop();
  // 100 expected; generous bounds because CI machines are noisy.
  EXPECT_GT(count.load(), 60);
  EXPECT_LT(count.load(), 130);
  auto s = loop.Stats();
  EXPECT_NEAR(s.frequency_hz, 200.0, 40.0);
}

TEST(PeriodicLoop, StopIsIdempotentAndRejectsBadRate) {
  PeriodicLoop loop(100.0, [](double) {});
  loop.Start();
  loop.Stop();
  loop.Stop();
  EXPECT_FALSE(loop.running());
  EXPECT_THROW(PeriodicLoop(0.0, [](double) {}), std::invalid_argument);
}

TEST(PeriodicLoop, OverrunsCounted) {
  PeriodicLoop loop(100.0, [](double) { std::this_thread::sleep_for(std::chrono::milliseconds(15)); });
  loop.Start();
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  loop.Stop();
  EXPECT_GT(loop.Stats().overruns, 0u);
}
