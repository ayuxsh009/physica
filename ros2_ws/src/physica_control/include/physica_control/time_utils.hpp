// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

#include <time.h>

#include <chrono>
#include <cstdint>

namespace physica_control {

// CLOCK_MONOTONIC in nanoseconds; matches Python's time.monotonic_ns() on Linux.
inline std::uint64_t MonotonicNowNs() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL +
         static_cast<std::uint64_t>(ts.tv_nsec);
}

inline double SteadyNowS() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace physica_control
