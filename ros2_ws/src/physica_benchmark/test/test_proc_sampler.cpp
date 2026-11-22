// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>

#include "physica_benchmark/proc_sampler.hpp"

using namespace physica_benchmark;

TEST(ProcSampler, ParsesStatWithSpacesInComm) {
  const std::string line = "123 (weird ) name) S 1 2 3 4 5 6 7 8 9 10 250 50 0 0 20 0";
  std::uint64_t t = 0;
  ASSERT_TRUE(ParseStatTicks(line, &t));
  EXPECT_EQ(t, 300u);
  EXPECT_FALSE(ParseStatTicks("garbage", &t));
}

TEST(ProcSampler, FindsAndMeasuresThisProcess) {
  ProcSampler s({"test_proc_sampler"});
  auto now = [] {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  };
  s.Sample(now());
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(300);
  volatile double x = 0;
  while (std::chrono::steady_clock::now() < end) x = x + 1.0;  // burn CPU
  auto out = s.Sample(now());
  bool found = false;
  for (const auto& p : out) {
    if (p.pid == getpid()) {
      found = true;
      EXPECT_GT(p.cpu_percent, 30.0);
      EXPECT_GT(p.rss_mb, 0.1);
    }
  }
  EXPECT_TRUE(found);
}
