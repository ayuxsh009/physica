// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

namespace physica_control {

// CPU usage of this process (all threads, % of one core) since the previous Sample(), and
// resident memory. Linux only (/proc/self/statm, getrusage).
class ProcessStats {
 public:
  ProcessStats();
  void Sample();
  double cpu_percent() const { return cpu_percent_; }
  double memory_mb() const { return memory_mb_; }

 private:
  double last_cpu_s_ = 0.0;
  double last_wall_s_ = 0.0;
  double cpu_percent_ = 0.0;
  double memory_mb_ = 0.0;
};

}  // namespace physica_control
