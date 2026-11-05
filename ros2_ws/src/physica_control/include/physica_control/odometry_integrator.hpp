// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

#include "physica_control/diff_drive_kinematics.hpp"

namespace physica_control {

struct Pose2D {
  double x = 0.0;
  double y = 0.0;
  double theta = 0.0;
};

double NormalizeAngle(double a);  // to (-pi, pi]

// Integrates wheel joint *positions* (rad) into a planar pose. Uses the exact arc solution
// for constant curvature between samples (falls back to a straight line when dtheta ~ 0).
class OdometryIntegrator {
 public:
  explicit OdometryIntegrator(const DiffDriveKinematics& kin) : kin_(kin) {}

  // Returns false (and only stores the positions) on the first call or if dt <= 0.
  bool Update(double left_pos, double right_pos, double dt);
  // Same, but the heading increment is a complementary blend of the wheel estimate and a
  // gyro yaw rate (rad/s): dtheta = gyro_weight * gyro_z * dt + (1 - gyro_weight) * dtheta_wheels.
  // Wheel slip corrupts heading far more than distance, so fusing the gyro removes most
  // odometry drift.
  bool UpdateWithGyro(double left_pos, double right_pos, double dt, double gyro_z, double gyro_weight);
  void Reset(const Pose2D& pose = {});

  const Pose2D& pose() const { return pose_; }
  double linear_velocity() const { return v_; }
  double angular_velocity() const { return w_; }
  double distance_travelled() const { return distance_; }

 private:
  DiffDriveKinematics kin_;
  Pose2D pose_;
  double v_ = 0.0, w_ = 0.0, distance_ = 0.0;
  double last_left_ = 0.0, last_right_ = 0.0;
  bool initialized_ = false;
};

}  // namespace physica_control
