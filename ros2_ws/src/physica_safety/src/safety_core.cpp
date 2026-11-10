// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_safety/safety_core.hpp"

#include <algorithm>
#include <cmath>

namespace physica_safety {

void EmergencyStopLatch::Trigger(const std::string& reason) {
  if (!latched_) ++count_;
  latched_ = true;
  reason_ = reason.empty() ? "unspecified" : reason;
}

bool EmergencyStopLatch::Reset(const std::string& confirmation) {
  if (!latched_) return true;
  if (confirmation != kConfirmation) return false;
  latched_ = false;
  reason_.clear();
  return true;
}

CorridorDistances AnalyzeScan(const std::vector<float>& ranges, double angle_min,
                              double angle_increment, double range_min, double range_max,
                              double half_width, double lidar_offset_x) {
  CorridorDistances d;
  for (std::size_t i = 0; i < ranges.size(); ++i) {
    const double r = ranges[i];
    if (!std::isfinite(r) || r < range_min || r > range_max) continue;
    d.valid = true;
    const double a = angle_min + angle_increment * static_cast<double>(i);
    const double x = r * std::cos(a) + lidar_offset_x;
    const double y = r * std::sin(a);
    const double dist = std::hypot(x, y);
    if (dist < d.closest) {
      d.closest = dist;
      d.closest_bearing = std::atan2(y, x);
    }
    if (std::abs(y) <= half_width) {
      if (x >= 0.0) d.front = std::min(d.front, x);
      else d.rear = std::min(d.rear, -x);
    }
    if (std::abs(x) <= half_width) {
      if (y > 0.0) d.left = std::min(d.left, y);
      else d.right = std::min(d.right, -y);
    }
  }
  // A scan with no valid returns in open space is still a valid scan (everything beyond
  // range_max), as long as it contained measurements at all.
  if (!ranges.empty()) d.valid = true;
  return d;
}

namespace {
void Raise(GateOutput* o, SafetyLevel l) {
  if (static_cast<int>(l) > static_cast<int>(o->level)) o->level = l;
}
}  // namespace

GateOutput EvaluateGate(const GateInput& in, const SafetyLimits& lim) {
  GateOutput out;
  if (in.estop_latched) {
    out.level = SafetyLevel::kEstop;
    out.violations.push_back("estop_latched");
    return out;
  }
  if (!std::isfinite(in.requested.linear) || !std::isfinite(in.requested.angular)) {
    out.violations.push_back("invalid_command");
    Raise(&out, SafetyLevel::kBlocked);
    return out;
  }
  if (!in.scan_fresh || !in.distances.valid) {
    out.violations.push_back("lidar_timeout");
    out.level = SafetyLevel::kFault;
    return out;
  }
  if (!in.command_fresh) return out;  // nobody is commanding: hold still, not a violation

  Velocity v = in.requested;
  if (std::abs(v.linear) > lim.max_linear || std::abs(v.angular) > lim.max_angular) {
    out.violations.push_back("limit_clamped");
    Raise(&out, SafetyLevel::kLimited);
    v.linear = std::clamp(v.linear, -lim.max_linear, lim.max_linear);
    v.angular = std::clamp(v.angular, -lim.max_angular, lim.max_angular);
  }

  const double dist = v.linear >= 0.0 ? in.distances.front : in.distances.rear;
  if (v.linear != 0.0) {
    const char* dir = v.linear > 0.0 ? "front" : "rear";
    if (dist <= lim.stop_distance) {
      out.violations.push_back(std::string("obstacle_") + dir + "_blocked");
      Raise(&out, SafetyLevel::kBlocked);
      v.linear = 0.0;  // rotation in place remains allowed so the robot can turn away
    } else if (dist < lim.slow_distance) {
      double scale = (dist - lim.stop_distance) / (lim.slow_distance - lim.stop_distance);
      scale = std::clamp(scale, lim.min_slow_scale, 1.0);
      out.violations.push_back(std::string("obstacle_") + dir + "_slowdown");
      Raise(&out, SafetyLevel::kLimited);
      v.linear *= scale;
    }
  }
  out.safe = v;
  return out;
}

const char* ToString(SafetyLevel l) {
  switch (l) {
    case SafetyLevel::kOk: return "OK";
    case SafetyLevel::kLimited: return "LIMITED";
    case SafetyLevel::kBlocked: return "BLOCKED";
    case SafetyLevel::kEstop: return "ESTOP";
    case SafetyLevel::kFault: return "FAULT";
  }
  return "UNKNOWN";
}

}  // namespace physica_safety
