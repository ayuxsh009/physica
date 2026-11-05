// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

namespace physica_control {

struct WheelSpeeds {
  double left = 0.0;   // rad/s
  double right = 0.0;  // rad/s
};

// Differential-drive kinematics.
//   v_l = (v - w*L/2) / r,  v_r = (v + w*L/2) / r
class DiffDriveKinematics {
 public:
  DiffDriveKinematics(double wheel_separation, double wheel_radius,
                      double max_wheel_speed = 0.0 /* rad/s, 0 = unlimited */);

  // Inverse kinematics. If a wheel would exceed max_wheel_speed both wheels are scaled by
  // the same factor, which preserves the path curvature.
  WheelSpeeds ToWheelSpeeds(double linear, double angular) const;
  // Forward kinematics: returns body linear (m/s) and angular (rad/s) velocity.
  void ToBodyTwist(const WheelSpeeds& w, double* linear, double* angular) const;

  double wheel_separation() const { return separation_; }
  double wheel_radius() const { return radius_; }

 private:
  double separation_;
  double radius_;
  double max_wheel_speed_;
};

}  // namespace physica_control
