// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

namespace physica_benchmark {

struct ProcSample {
  int pid = 0;
  std::string name;          // executable basename or matched pattern
  double cpu_percent = 0.0;  // of one core, since previous sample
  double rss_mb = 0.0;
};

// Parses utime+stime (fields 14, 15) from a /proc/<pid>/stat line. The comm field (2) may
// contain spaces and parentheses, so parsing starts after the last ')'.
bool ParseStatTicks(const std::string& stat_line, std::uint64_t* ticks);

// Samples CPU and memory of processes whose /proc/<pid>/cmdline contains any of `patterns`.
class ProcSampler {
 public:
  explicit ProcSampler(std::vector<std::string> patterns, std::string proc_root = "/proc");
  std::vector<ProcSample> Sample(double now_s);

 private:
  std::vector<std::string> patterns_;
  std::string root_;
  std::map<int, std::pair<std::uint64_t, double>> last_;  // pid -> (ticks, time)
  long ticks_per_s_;
};

}  // namespace physica_benchmark
