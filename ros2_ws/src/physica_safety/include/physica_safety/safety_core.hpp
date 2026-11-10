// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
//
// ROS-independent safety logic. The safety_controller node is a thin wrapper around these.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace physica_safety {

// Latched emergency stop: once triggered it stays latched until an explicit reset with the
// confirmation string "RESET".
class EmergencyStopLatch {
 public:
  void Trigger(const std::string& reason);
  // Returns true if the latch was cleared (or was not latched).
  bool Reset(const std::string& confirmation);
  bool latched() const { return latched_; }
  const std::string& reason() const { return reason_; }
  std::uint64_t trigger_count() const { return count_; }

  static constexpr const char* kConfirmation = "RESET";

 private:
  bool latched_ = false;
  std::string reason_;
  std::uint64_t count_ = 0;
};

// Times out if not fed within `timeout_s`. Before the first Feed() it measures from the
// construction/Reset time, so a sensor that never starts is also detected.
class Watchdog {
 public:
  Watchdog(double timeout_s, double now_s) : timeout_s_(timeout_s), last_s_(now_s) {}
  void Feed(double now_s) {
    last_s_ = now_s;
    fed_ = true;
  }
  bool Expired(double now_s) const { return (now_s - last_s_) > timeout_s_; }
  bool ever_fed() const { return fed_; }
  double age(double now_s) const { return now_s - last_s_; }
  void Reset(double now_s) {
    last_s_ = now_s;
    fed_ = false;
  }
  double timeout() const { return timeout_s_; }

 private:
  double timeout_s_;
  double last_s_;
  bool fed_ = false;
};

struct SafetyLimits {
  double max_linear = 0.5;     // m/s
  double max_angular = 1.5;    // rad/s
  double stop_distance = 0.35; // m, measured from the LiDAR origin along the travel corridor
  double slow_distance = 0.9;  // m, start scaling speed down below this
  double robot_half_width = 0.2;  // m, corridor half width (robot half width + margin)
  double min_slow_scale = 0.2;    // never scale below this fraction while above stop_distance
};

struct Velocity {
  double linear = 0.0;
  double angular = 0.0;
};

// Minimum obstacle distances in the forward and reverse travel corridors.
struct CorridorDistances {
  double front = 1e9;
  double rear = 1e9;
  double left = 1e9;
  double right = 1e9;
  double closest = 1e9;
  double closest_bearing = 0.0;
  bool valid = false;
};

// Converts a planar scan into corridor distances. Points with |y| <= half_width and x>0
// count as "front", x<0 as "rear". Non-finite ranges and ranges outside [range_min,
// range_max] are ignored. `lidar_offset_x` shifts points from the LiDAR frame to base_link.
CorridorDistances AnalyzeScan(const std::vector<float>& ranges, double angle_min,
                              double angle_increment, double range_min, double range_max,
                              double half_width, double lidar_offset_x = 0.0);

enum class SafetyLevel : std::uint8_t { kOk = 0, kLimited = 1, kBlocked = 2, kEstop = 3, kFault = 4 };

struct GateInput {
  Velocity requested;
  bool command_fresh = false;      // a command arrived within the command timeout
  bool scan_fresh = false;         // LiDAR data within the sensor timeout
  bool estop_latched = false;
  CorridorDistances distances;
};

struct GateOutput {
  Velocity safe;
  SafetyLevel level = SafetyLevel::kOk;
  std::vector<std::string> violations;
};

// Single decision point between the requested and the actuated velocity.
// Order: e-stop > invalid input > sensor fault > stale command > limits > obstacles.
GateOutput EvaluateGate(const GateInput& in, const SafetyLimits& limits);

const char* ToString(SafetyLevel l);

}  // namespace physica_safety
