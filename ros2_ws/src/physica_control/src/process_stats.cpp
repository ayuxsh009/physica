// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_control/process_stats.hpp"

#include <sys/resource.h>
#include <unistd.h>

#include <chrono>
#include <fstream>

namespace physica_control {
namespace {
double CpuSeconds() {
  rusage ru{};
  getrusage(RUSAGE_SELF, &ru);
  return ru.ru_utime.tv_sec + ru.ru_utime.tv_usec * 1e-6 + ru.ru_stime.tv_sec +
         ru.ru_stime.tv_usec * 1e-6;
}
double WallSeconds() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

ProcessStats::ProcessStats() : last_cpu_s_(CpuSeconds()), last_wall_s_(WallSeconds()) {}

void ProcessStats::Sample() {
  const double cpu = CpuSeconds(), wall = WallSeconds();
  if (wall > last_wall_s_) cpu_percent_ = 100.0 * (cpu - last_cpu_s_) / (wall - last_wall_s_);
  last_cpu_s_ = cpu;
  last_wall_s_ = wall;
  std::ifstream f("/proc/self/statm");
  long size = 0, resident = 0;
  if (f >> size >> resident) {
    memory_mb_ = static_cast<double>(resident) * static_cast<double>(sysconf(_SC_PAGESIZE)) / 1048576.0;
  }
}

}  // namespace physica_control
