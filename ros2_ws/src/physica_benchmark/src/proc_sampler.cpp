// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_benchmark/proc_sampler.hpp"

#include <dirent.h>
#include <unistd.h>

#include <fstream>
#include <sstream>

namespace physica_benchmark {

bool ParseStatTicks(const std::string& line, std::uint64_t* ticks) {
  const auto close = line.rfind(')');
  if (close == std::string::npos) return false;
  std::istringstream ss(line.substr(close + 2));
  std::string tok;
  // After comm: field 3 (state) is index 0 here; utime is field 14 -> index 11.
  for (int i = 0; i < 11; ++i) {
    if (!(ss >> tok)) return false;
  }
  std::uint64_t ut = 0, st = 0;
  if (!(ss >> ut >> st)) return false;
  *ticks = ut + st;
  return true;
}

ProcSampler::ProcSampler(std::vector<std::string> patterns, std::string proc_root)
    : patterns_(std::move(patterns)), root_(std::move(proc_root)), ticks_per_s_(sysconf(_SC_CLK_TCK)) {}

std::vector<ProcSample> ProcSampler::Sample(double now_s) {
  std::vector<ProcSample> out;
  DIR* d = opendir(root_.c_str());
  if (!d) return out;
  std::map<int, std::pair<std::uint64_t, double>> seen;
  while (dirent* e = readdir(d)) {
    const int pid = atoi(e->d_name);
    if (pid <= 0) continue;
    const std::string base = root_ + "/" + e->d_name;
    std::ifstream cf(base + "/cmdline", std::ios::binary);
    std::string cmd((std::istreambuf_iterator<char>(cf)), std::istreambuf_iterator<char>());
    // Skip shells / wrappers whose command line merely *mentions* a node (e.g. bash -c "...",
    // or the python process of `ros2 run`, which then execs the real node as a child).
    std::vector<std::string> argv;
    for (std::size_t a = 0; a < cmd.size();) {
      const std::size_t b = cmd.find('\0', a);
      argv.push_back(cmd.substr(a, b == std::string::npos ? std::string::npos : b - a));
      if (b == std::string::npos) break;
      a = b + 1;
    }
    auto basename_of = [](const std::string& x) { return x.substr(x.rfind('/') == std::string::npos ? 0 : x.rfind('/') + 1); };
    const std::string exe = argv.empty() ? "" : basename_of(argv[0]);
    if (exe == "bash" || exe == "sh" || exe == "zsh" || exe == "timeout") continue;
    if (exe.rfind("python", 0) == 0 && argv.size() > 1 && basename_of(argv[1]) == "ros2") continue;
    for (auto& c : cmd) if (c == '\0') c = ' ';
    std::string matched;
    for (const auto& p : patterns_) {
      if (cmd.find(p) != std::string::npos) {
        matched = p;
        break;
      }
    }
    if (matched.empty()) continue;
    std::ifstream sf(base + "/stat");
    std::string line;
    std::getline(sf, line);
    std::uint64_t ticks;
    if (!ParseStatTicks(line, &ticks)) continue;
    ProcSample s;
    s.pid = pid;
    s.name = matched;
    auto it = last_.find(pid);
    if (it != last_.end() && now_s > it->second.second) {
      s.cpu_percent = 100.0 * static_cast<double>(ticks - it->second.first) / ticks_per_s_ /
                      (now_s - it->second.second);
    }
    seen[pid] = {ticks, now_s};
    std::ifstream mf(base + "/statm");
    long size = 0, rss = 0;
    if (mf >> size >> rss) s.rss_mb = rss * static_cast<double>(sysconf(_SC_PAGESIZE)) / 1048576.0;
    out.push_back(s);
  }
  closedir(d);
  last_ = std::move(seen);
  return out;
}

}  // namespace physica_benchmark
