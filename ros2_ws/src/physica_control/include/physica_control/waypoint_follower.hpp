// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

#include <cstddef>
#include <vector>

#include "physica_control/odometry_integrator.hpp"
#include "physica_control/pid_controller.hpp"
#include "physica_control/velocity_limiter.hpp"

namespace physica_control {

struct Point2D {
  double x = 0.0;
  double y = 0.0;
};

struct WaypointFollowerConfig {
  double lookahead = 0.4;               // m, carrot distance along the path
  double max_speed = 0.35;              // m/s, upper bound (per-goal max_speed may lower it)
  double min_speed = 0.05;              // m/s, floor while approaching the goal
  double goal_tolerance = 0.15;         // m
  double rotate_in_place_angle = 0.9;   // rad, heading error above which linear speed = 0
  double slowdown_distance = 0.6;       // m before the goal where speed ramps down
  PidGains heading_pid{2.0, 0.0, 0.1, 0.5, 1.5};
};

struct FollowerOutput {
  enum class Status { kIdle, kActive, kSucceeded };
  Status status = Status::kIdle;
  Twist2D command;
  std::size_t current_index = 0;   // index of the path segment being tracked
  double cross_track_error = 0.0;  // m, distance from the path
  double distance_remaining = 0.0; // m, along the path
};

// Carrot-following path tracker: projects the robot onto the path (monotonic progress),
// aims at a point `lookahead` metres further along, and steers with a heading PID.
class WaypointFollower {
 public:
  explicit WaypointFollower(const WaypointFollowerConfig& cfg = {});

  // Returns false for an empty path. A single-point path is a "go to point" goal.
  bool SetPath(const std::vector<Point2D>& path, double max_speed = 0.0);
  void Clear();
  bool active() const { return active_; }
  FollowerOutput Compute(const Pose2D& pose, double dt);
  const WaypointFollowerConfig& config() const { return cfg_; }

 private:
  WaypointFollowerConfig cfg_;
  PidController pid_;
  std::vector<Point2D> path_;
  std::vector<double> cumulative_;  // arc length at each vertex
  std::size_t index_ = 0;
  double speed_ = 0.0;
  bool active_ = false;
};

}  // namespace physica_control
