// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
//
// ROS-independent bookkeeping for a stream of commands: sequence gaps, duplicates,
// reordering and one-way latency. Deliberately has no rclcpp dependency so it can be
// unit-tested in isolation.
#pragma once

#include <cstdint>
#include <optional>

namespace physica_control {

struct LatencySummary {
  std::uint64_t samples = 0;
  double mean_ms = 0.0;
  double min_ms = 0.0;
  double max_ms = 0.0;
};

class CommandStats {
 public:
  enum class Outcome { kFirst, kInOrder, kGap, kDuplicate, kReordered };

  // Record one command. `sent_ns` and `received_ns` must come from the same
  // CLOCK_MONOTONIC (same host). A sent_ns of 0 means "not stamped" and is
  // excluded from latency statistics.
  Outcome Record(std::uint64_t command_id, std::uint64_t sent_ns, std::uint64_t received_ns);

  std::uint64_t received() const { return received_; }
  // Commands that were never seen, inferred from gaps in command_id.
  std::uint64_t missing() const { return missing_; }
  std::uint64_t duplicates() const { return duplicates_; }
  std::uint64_t reordered() const { return reordered_; }
  // Samples where received_ns < sent_ns (clock mismatch) are counted here, not in latency.
  std::uint64_t invalid_latency() const { return invalid_latency_; }
  std::optional<std::uint64_t> last_id() const { return last_id_; }
  LatencySummary latency() const;

  void Reset();

 private:
  std::uint64_t received_ = 0;
  std::uint64_t missing_ = 0;
  std::uint64_t duplicates_ = 0;
  std::uint64_t reordered_ = 0;
  std::uint64_t invalid_latency_ = 0;
  std::optional<std::uint64_t> last_id_;

  std::uint64_t latency_samples_ = 0;
  double latency_sum_ms_ = 0.0;
  double latency_min_ms_ = 0.0;
  double latency_max_ms_ = 0.0;
};

}  // namespace physica_control
