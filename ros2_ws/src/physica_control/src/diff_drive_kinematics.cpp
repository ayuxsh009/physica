// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_control/diff_drive_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace physica_control {

DiffDriveKinematics::DiffDriveKinematics(double wheel_separation, double wheel_radius,
                                         double max_wheel_speed)
    : separation_(wheel_separation), radius_(wheel_radius), max_wheel_speed_(max_wheel_speed) {
  if (!(wheel_separation > 0.0) || !(wheel_radius > 0.0) || max_wheel_speed < 0.0) {
    throw std::invalid_argument("wheel_separation and wheel_radius must be > 0");
  }
}

WheelSpeeds DiffDriveKinematics::ToWheelSpeeds(double linear, double angular) const {
  if (!std::isfinite(linear) || !std::isfinite(angular)) return {};
  WheelSpeeds w;
  w.left = (linear - angular * separation_ / 2.0) / radius_;
  w.right = (linear + angular * separation_ / 2.0) / radius_;
  if (max_wheel_speed_ > 0.0) {
    const double peak = std::max(std::abs(w.left), std::abs(w.right));
    if (peak > max_wheel_speed_) {
      const double s = max_wheel_speed_ / peak;
      w.left *= s;
      w.right *= s;
    }
  }
  return w;
}

void DiffDriveKinematics::ToBodyTwist(const WheelSpeeds& w, double* linear, double* angular) const {
  *linear = radius_ * (w.right + w.left) / 2.0;
  *angular = radius_ * (w.right - w.left) / separation_;
}

}  // namespace physica_control
