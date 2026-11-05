// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_control/command_stats.hpp"

#include <algorithm>

namespace physica_control {

CommandStats::Outcome CommandStats::Record(std::uint64_t command_id, std::uint64_t sent_ns,
                                           std::uint64_t received_ns) {
  ++received_;

  if (sent_ns != 0) {
    if (received_ns >= sent_ns) {
      const double ms = static_cast<double>(received_ns - sent_ns) / 1e6;
      if (latency_samples_ == 0) {
        latency_min_ms_ = latency_max_ms_ = ms;
      } else {
        latency_min_ms_ = std::min(latency_min_ms_, ms);
        latency_max_ms_ = std::max(latency_max_ms_, ms);
      }
      latency_sum_ms_ += ms;
      ++latency_samples_;
    } else {
      ++invalid_latency_;
    }
  }

  if (!last_id_) {
    last_id_ = command_id;
    return Outcome::kFirst;
  }
  const std::uint64_t last = *last_id_;
  if (command_id == last) {
    ++duplicates_;
    return Outcome::kDuplicate;
  }
  if (command_id < last) {
    // A late arrival fills a gap we already counted as missing.
    ++reordered_;
    if (missing_ > 0) --missing_;
    return Outcome::kReordered;
  }
  last_id_ = command_id;
  if (command_id == last + 1) return Outcome::kInOrder;
  missing_ += command_id - last - 1;
  return Outcome::kGap;
}

LatencySummary CommandStats::latency() const {
  LatencySummary s;
  s.samples = latency_samples_;
  if (latency_samples_ > 0) {
    s.mean_ms = latency_sum_ms_ / static_cast<double>(latency_samples_);
    s.min_ms = latency_min_ms_;
    s.max_ms = latency_max_ms_;
  }
  return s;
}

void CommandStats::Reset() { *this = CommandStats(); }

}  // namespace physica_control
