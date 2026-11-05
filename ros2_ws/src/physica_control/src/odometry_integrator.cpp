// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_control/odometry_integrator.hpp"

#include <cmath>

namespace physica_control {

double NormalizeAngle(double a) {
  if (!std::isfinite(a)) return 0.0;
  a = std::fmod(a + M_PI, 2.0 * M_PI);
  if (a <= 0.0) a += 2.0 * M_PI;
  return a - M_PI;
}

bool OdometryIntegrator::Update(double left_pos, double right_pos, double dt) {
  return UpdateWithGyro(left_pos, right_pos, dt, 0.0, 0.0);
}

bool OdometryIntegrator::UpdateWithGyro(double left_pos, double right_pos, double dt, double gyro_z,
                                        double gyro_weight) {
  if (!std::isfinite(left_pos) || !std::isfinite(right_pos)) return false;
  if (!std::isfinite(gyro_z) || !(gyro_weight >= 0.0 && gyro_weight <= 1.0)) {
    gyro_weight = 0.0;
    gyro_z = 0.0;
  }
  if (!initialized_) {
    last_left_ = left_pos;
    last_right_ = right_pos;
    initialized_ = true;
    return false;
  }
  if (dt <= 0.0) return false;
  const double r = kin_.wheel_radius();
  const double dl = (left_pos - last_left_) * r;
  const double dr = (right_pos - last_right_) * r;
  last_left_ = left_pos;
  last_right_ = right_pos;

  const double ds = (dr + dl) / 2.0;
  const double dth = (1.0 - gyro_weight) * (dr - dl) / kin_.wheel_separation() +
                     gyro_weight * gyro_z * dt;
  if (std::abs(dth) < 1e-9) {
    pose_.x += ds * std::cos(pose_.theta);
    pose_.y += ds * std::sin(pose_.theta);
  } else {
    const double radius = ds / dth;
    pose_.x += radius * (std::sin(pose_.theta + dth) - std::sin(pose_.theta));
    pose_.y -= radius * (std::cos(pose_.theta + dth) - std::cos(pose_.theta));
  }
  pose_.theta = NormalizeAngle(pose_.theta + dth);
  // Joint-state samples arrive with jittery spacing; low-pass the finite-difference velocity.
  constexpr double kAlpha = 0.3;
  v_ += kAlpha * (ds / dt - v_);
  w_ += kAlpha * (dth / dt - w_);
  distance_ += std::abs(ds);
  return true;
}

void OdometryIntegrator::Reset(const Pose2D& pose) {
  pose_ = pose;
  v_ = w_ = distance_ = 0.0;
  initialized_ = false;
}

}  // namespace physica_control
