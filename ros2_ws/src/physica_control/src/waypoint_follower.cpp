// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_control/waypoint_follower.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace physica_control {

WaypointFollower::WaypointFollower(const WaypointFollowerConfig& cfg)
    : cfg_(cfg), pid_(cfg.heading_pid) {}

bool WaypointFollower::SetPath(const std::vector<Point2D>& path, double max_speed) {
  if (path.empty()) return false;
  for (const auto& p : path) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return false;
  }
  path_ = path;
  cumulative_.assign(path_.size(), 0.0);
  for (std::size_t i = 1; i < path_.size(); ++i) {
    cumulative_[i] = cumulative_[i - 1] +
                     std::hypot(path_[i].x - path_[i - 1].x, path_[i].y - path_[i - 1].y);
  }
  index_ = 0;
  speed_ = (max_speed > 0.0) ? std::min(max_speed, cfg_.max_speed) : cfg_.max_speed;
  pid_.Reset();
  active_ = true;
  return true;
}

void WaypointFollower::Clear() {
  path_.clear();
  cumulative_.clear();
  active_ = false;
  pid_.Reset();
}

FollowerOutput WaypointFollower::Compute(const Pose2D& pose, double dt) {
  FollowerOutput out;
  if (!active_) return out;
  out.status = FollowerOutput::Status::kActive;

  // 1. Project onto the path, searching forward from the current segment only.
  Point2D proj = path_[0];
  double proj_s = 0.0;
  double best = std::numeric_limits<double>::infinity();
  if (path_.size() == 1) {
    best = std::hypot(pose.x - proj.x, pose.y - proj.y);
    // Treat the robot's position as "start", the point as the end of a 1-segment path.
  } else {
    for (std::size_t i = index_; i + 1 < path_.size(); ++i) {
      const Point2D a = path_[i], b = path_[i + 1];
      const double vx = b.x - a.x, vy = b.y - a.y;
      const double len2 = vx * vx + vy * vy;
      double t = len2 > 0.0 ? ((pose.x - a.x) * vx + (pose.y - a.y) * vy) / len2 : 0.0;
      t = std::clamp(t, 0.0, 1.0);
      const Point2D p{a.x + t * vx, a.y + t * vy};
      const double d = std::hypot(pose.x - p.x, pose.y - p.y);
      if (d < best - 1e-9) {
        best = d;
        proj = p;
        proj_s = cumulative_[i] + t * std::sqrt(len2);
        index_ = i;
      }
    }
  }
  out.current_index = index_;
  out.cross_track_error = (path_.size() == 1) ? 0.0 : best;

  const Point2D goal = path_.back();
  const double to_goal = std::hypot(goal.x - pose.x, goal.y - pose.y);
  out.distance_remaining =
      (path_.size() == 1) ? to_goal : (cumulative_.back() - proj_s) + 0.0;
  if (to_goal <= cfg_.goal_tolerance) {
    out.status = FollowerOutput::Status::kSucceeded;
    out.distance_remaining = to_goal;
    active_ = false;
    pid_.Reset();
    return out;
  }

  // 2. Carrot point `lookahead` metres beyond the projection.
  Point2D target = goal;
  if (path_.size() > 1) {
    const double s_target = proj_s + cfg_.lookahead;
    for (std::size_t i = index_; i + 1 < path_.size(); ++i) {
      if (cumulative_[i + 1] >= s_target) {
        const double seg = cumulative_[i + 1] - cumulative_[i];
        const double t = seg > 0.0 ? (s_target - cumulative_[i]) / seg : 0.0;
        target = {path_[i].x + t * (path_[i + 1].x - path_[i].x),
                  path_[i].y + t * (path_[i + 1].y - path_[i].y)};
        break;
      }
    }
  }

  // 3. Steering and speed.
  const double heading_err =
      NormalizeAngle(std::atan2(target.y - pose.y, target.x - pose.x) - pose.theta);
  out.command.angular = pid_.Update(heading_err, dt);
  double v = 0.0;
  if (std::abs(heading_err) < cfg_.rotate_in_place_angle) {
    v = speed_ * std::cos(heading_err);
    const double remaining = std::min(out.distance_remaining, to_goal + cfg_.lookahead);
    if (remaining < cfg_.slowdown_distance) {
      v *= std::max(remaining / cfg_.slowdown_distance, 0.0);
      v = std::max(v, cfg_.min_speed);
    }
  }
  out.command.linear = v;
  return out;
}

}  // namespace physica_control
