// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>

#include <cmath>
#include <stdexcept>

#include "physica_control/diff_drive_kinematics.hpp"
#include "physica_control/odometry_integrator.hpp"

using namespace physica_control;

TEST(Kinematics, StraightLine) {
  DiffDriveKinematics k(0.3, 0.05);
  auto w = k.ToWheelSpeeds(0.5, 0.0);
  EXPECT_DOUBLE_EQ(w.left, 10.0);
  EXPECT_DOUBLE_EQ(w.right, 10.0);
}

TEST(Kinematics, RotateInPlace) {
  DiffDriveKinematics k(0.3, 0.05);
  auto w = k.ToWheelSpeeds(0.0, 1.0);
  EXPECT_DOUBLE_EQ(w.left, -3.0);
  EXPECT_DOUBLE_EQ(w.right, 3.0);
}

TEST(Kinematics, RoundTrip) {
  DiffDriveKinematics k(0.32, 0.06);
  auto w = k.ToWheelSpeeds(0.37, -0.8);
  double v, om;
  k.ToBodyTwist(w, &v, &om);
  EXPECT_NEAR(v, 0.37, 1e-12);
  EXPECT_NEAR(om, -0.8, 1e-12);
}

TEST(Kinematics, SaturationPreservesCurvature) {
  DiffDriveKinematics k(0.3, 0.05, 5.0);
  auto w = k.ToWheelSpeeds(0.5, 1.0);  // unsaturated: 7, 13
  EXPECT_NEAR(std::max(std::abs(w.left), std::abs(w.right)), 5.0, 1e-12);
  EXPECT_NEAR(w.left / w.right, 7.0 / 13.0, 1e-12);
}

TEST(Kinematics, RejectsBadGeometry) {
  EXPECT_THROW(DiffDriveKinematics(0.0, 0.05), std::invalid_argument);
  EXPECT_THROW(DiffDriveKinematics(0.3, -1.0), std::invalid_argument);
}

TEST(Angle, Normalize) {
  EXPECT_NEAR(NormalizeAngle(3 * M_PI), M_PI, 1e-12);
  EXPECT_NEAR(NormalizeAngle(-M_PI / 2 - 2 * M_PI), -M_PI / 2, 1e-12);
  EXPECT_NEAR(NormalizeAngle(0.1), 0.1, 1e-12);
}

TEST(Odometry, FirstSampleOnlyInitialises) {
  OdometryIntegrator odo(DiffDriveKinematics(0.3, 0.05));
  EXPECT_FALSE(odo.Update(5.0, 5.0, 0.02));
  EXPECT_DOUBLE_EQ(odo.pose().x, 0.0);
}

TEST(Odometry, StraightDistance) {
  OdometryIntegrator odo(DiffDriveKinematics(0.3, 0.05));
  odo.Update(0.0, 0.0, 0.0);
  ASSERT_TRUE(odo.Update(20.0, 20.0, 1.0));  // 20 rad * 0.05 m = 1 m
  EXPECT_NEAR(odo.pose().x, 1.0, 1e-12);
  EXPECT_NEAR(odo.pose().y, 0.0, 1e-12);
  EXPECT_NEAR(odo.linear_velocity(), 0.3, 1e-12);  // first filtered sample (alpha 0.3)
  for (int i = 2; i < 40; ++i) odo.Update(20.0 * i, 20.0 * i, 1.0);
  EXPECT_NEAR(odo.linear_velocity(), 1.0, 1e-4);
}

TEST(Odometry, FullCircleReturnsToStart) {
  // Drive a circle of radius 1 m in 1000 steps; exact-arc integration should close it.
  const double L = 0.3, r = 0.05, R = 1.0;
  OdometryIntegrator odo(DiffDriveKinematics(L, r));
  odo.Update(0.0, 0.0, 0.0);
  const int n = 1000;
  const double total_theta = 2 * M_PI;
  double left = 0, right = 0;
  for (int i = 0; i < n; ++i) {
    left += (R - L / 2) * (total_theta / n) / r;
    right += (R + L / 2) * (total_theta / n) / r;
    odo.Update(left, right, 0.01);
  }
  EXPECT_NEAR(odo.pose().x, 0.0, 1e-9);
  EXPECT_NEAR(odo.pose().y, 0.0, 1e-9);
  EXPECT_NEAR(odo.pose().theta, 0.0, 1e-9);
  EXPECT_NEAR(odo.distance_travelled(), 2 * M_PI * R, 1e-9);
}

TEST(Odometry, QuarterTurnArcEndpoint) {
  const double L = 0.3, r = 0.05, R = 1.0;
  OdometryIntegrator odo(DiffDriveKinematics(L, r));
  odo.Update(0.0, 0.0, 0.0);
  // One big step: the exact arc solution must land on (R, R).
  const double th = M_PI / 2;
  odo.Update((R - L / 2) * th / r, (R + L / 2) * th / r, 1.0);
  EXPECT_NEAR(odo.pose().x, 1.0, 1e-12);
  EXPECT_NEAR(odo.pose().y, 1.0, 1e-12);
  EXPECT_NEAR(odo.pose().theta, M_PI / 2, 1e-12);
}

TEST(Odometry, GyroOverridesSlippingWheels) {
  OdometryIntegrator odo(DiffDriveKinematics(0.3, 0.05));
  odo.UpdateWithGyro(0.0, 0.0, 0.0, 0.0, 1.0);
  // Wheels claim a 0.6 rad turn, gyro measured 0.5 rad over 1 s: trust the gyro fully.
  const double d = 0.6 * 0.3 / 2 / 0.05;
  odo.UpdateWithGyro(-d, d, 1.0, 0.5, 1.0);
  EXPECT_NEAR(odo.pose().theta, 0.5, 1e-12);
  // Weight 0 = pure wheels.
  OdometryIntegrator w(DiffDriveKinematics(0.3, 0.05));
  w.UpdateWithGyro(0.0, 0.0, 0.0, 0.0, 0.0);
  w.UpdateWithGyro(-d, d, 1.0, 0.5, 0.0);
  EXPECT_NEAR(w.pose().theta, 0.6, 1e-12);
}

TEST(Odometry, InvalidGyroFallsBackToWheels) {
  OdometryIntegrator odo(DiffDriveKinematics(0.3, 0.05));
  odo.UpdateWithGyro(0.0, 0.0, 0.0, 0.0, 1.0);
  const double d = 0.6 * 0.3 / 2 / 0.05;
  odo.UpdateWithGyro(-d, d, 1.0, NAN, 1.0);
  EXPECT_NEAR(odo.pose().theta, 0.6, 1e-12);
}
