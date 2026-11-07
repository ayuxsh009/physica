// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>

#include "physica_control/command_stats.hpp"

using physica_control::CommandStats;
using Outcome = CommandStats::Outcome;

TEST(CommandStats, InOrderStream) {
  CommandStats s;
  EXPECT_EQ(s.Record(1, 0, 0), Outcome::kFirst);
  EXPECT_EQ(s.Record(2, 0, 0), Outcome::kInOrder);
  EXPECT_EQ(s.Record(3, 0, 0), Outcome::kInOrder);
  EXPECT_EQ(s.received(), 3u);
  EXPECT_EQ(s.missing(), 0u);
  EXPECT_EQ(*s.last_id(), 3u);
}

TEST(CommandStats, FirstIdNeedNotBeOne) {
  CommandStats s;
  EXPECT_EQ(s.Record(42, 0, 0), Outcome::kFirst);
  EXPECT_EQ(s.missing(), 0u);
}

TEST(CommandStats, GapCountsMissing) {
  CommandStats s;
  s.Record(1, 0, 0);
  EXPECT_EQ(s.Record(5, 0, 0), Outcome::kGap);
  EXPECT_EQ(s.missing(), 3u);
}

TEST(CommandStats, LateArrivalReducesMissing) {
  CommandStats s;
  s.Record(1, 0, 0);
  s.Record(3, 0, 0);
  ASSERT_EQ(s.missing(), 1u);
  EXPECT_EQ(s.Record(2, 0, 0), Outcome::kReordered);
  EXPECT_EQ(s.missing(), 0u);
  EXPECT_EQ(s.reordered(), 1u);
  EXPECT_EQ(*s.last_id(), 3u);
}

TEST(CommandStats, Duplicate) {
  CommandStats s;
  s.Record(7, 0, 0);
  EXPECT_EQ(s.Record(7, 0, 0), Outcome::kDuplicate);
  EXPECT_EQ(s.duplicates(), 1u);
  EXPECT_EQ(s.missing(), 0u);
}

TEST(CommandStats, LatencyStatistics) {
  CommandStats s;
  s.Record(1, 1'000'000'000, 1'001'000'000);  // 1 ms
  s.Record(2, 2'000'000'000, 2'003'000'000);  // 3 ms
  const auto lat = s.latency();
  EXPECT_EQ(lat.samples, 2u);
  EXPECT_DOUBLE_EQ(lat.mean_ms, 2.0);
  EXPECT_DOUBLE_EQ(lat.min_ms, 1.0);
  EXPECT_DOUBLE_EQ(lat.max_ms, 3.0);
}

TEST(CommandStats, UnstampedAndInvalidLatencyExcluded) {
  CommandStats s;
  s.Record(1, 0, 5'000'000);              // unstamped
  s.Record(2, 9'000'000, 5'000'000);      // received before sent: clock mismatch
  EXPECT_EQ(s.latency().samples, 0u);
  EXPECT_EQ(s.invalid_latency(), 1u);
  EXPECT_EQ(s.received(), 2u);
}

TEST(CommandStats, Reset) {
  CommandStats s;
  s.Record(1, 1, 2);
  s.Record(4, 1, 2);
  s.Reset();
  EXPECT_EQ(s.received(), 0u);
  EXPECT_EQ(s.missing(), 0u);
  EXPECT_FALSE(s.last_id().has_value());
  EXPECT_EQ(s.latency().samples, 0u);
}
