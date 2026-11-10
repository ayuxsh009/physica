// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "physica_safety/safety_core.hpp"

using namespace physica_safety;

namespace {
GateInput Healthy(double v, double w, double front = 5.0, double rear = 5.0) {
  GateInput in;
  in.requested = {v, w};
  in.command_fresh = true;
  in.scan_fresh = true;
  in.distances.valid = true;
  in.distances.front = front;
  in.distances.rear = rear;
  return in;
}
}  // namespace

TEST(Estop, LatchesUntilCorrectConfirmation) {
  EmergencyStopLatch l;
  l.Trigger("test");
  EXPECT_TRUE(l.latched());
  EXPECT_EQ(l.reason(), "test");
  EXPECT_FALSE(l.Reset("reset"));
  EXPECT_FALSE(l.Reset(""));
  EXPECT_TRUE(l.latched());
  EXPECT_TRUE(l.Reset("RESET"));
  EXPECT_FALSE(l.latched());
}

TEST(Estop, RepeatedTriggerCountedOnce) {
  EmergencyStopLatch l;
  l.Trigger("a");
  l.Trigger("b");
  EXPECT_EQ(l.trigger_count(), 1u);
  EXPECT_EQ(l.reason(), "b");
  l.Reset("RESET");
  l.Trigger("");
  EXPECT_EQ(l.trigger_count(), 2u);
  EXPECT_EQ(l.reason(), "unspecified");
}

TEST(Watchdog, ExpiresWithoutFeed) {
  Watchdog w(0.5, 10.0);
  EXPECT_FALSE(w.Expired(10.4));
  EXPECT_TRUE(w.Expired(10.6));  // never-started sensor is detected
  w.Feed(10.6);
  EXPECT_FALSE(w.Expired(11.0));
  EXPECT_TRUE(w.Expired(11.2));
  EXPECT_TRUE(w.ever_fed());
}

TEST(Scan, FrontAndRearCorridors) {
  // 4 beams: 0 (front), pi/2 (left), pi (rear), -pi/2 (right)
  std::vector<float> r = {1.0f, 0.5f, 2.0f, 0.7f};
  auto d = AnalyzeScan(r, 0.0, M_PI / 2, 0.1, 10.0, 0.2);
  EXPECT_TRUE(d.valid);
  EXPECT_NEAR(d.front, 1.0, 1e-6);
  EXPECT_NEAR(d.rear, 2.0, 1e-6);
  EXPECT_NEAR(d.left, 0.5, 1e-6);
  EXPECT_NEAR(d.right, 0.7, 1e-6);
  EXPECT_NEAR(d.closest, 0.5, 1e-6);
  EXPECT_NEAR(d.closest_bearing, M_PI / 2, 1e-6);
}

TEST(Scan, PointsOutsideCorridorIgnoredForFront) {
  // Beam at 45 deg, 1 m: y = 0.707 > half width
  std::vector<float> r = {1.0f};
  auto d = AnalyzeScan(r, M_PI / 4, 0.1, 0.1, 10.0, 0.2);
  EXPECT_GT(d.front, 100.0);
}

TEST(Scan, InvalidRangesIgnored) {
  std::vector<float> r = {std::numeric_limits<float>::infinity(), 0.01f, NAN};
  auto d = AnalyzeScan(r, 0.0, 0.01, 0.1, 10.0, 0.2);
  EXPECT_TRUE(d.valid);  // open space
  EXPECT_GT(d.front, 100.0);
}

TEST(Scan, LidarOffsetApplied) {
  std::vector<float> r = {1.0f};
  auto d = AnalyzeScan(r, 0.0, 0.1, 0.1, 10.0, 0.2, 0.1);
  EXPECT_NEAR(d.front, 1.1, 1e-6);
}

TEST(Gate, PassesHealthyCommand) {
  auto o = EvaluateGate(Healthy(0.3, 0.2), {});
  EXPECT_EQ(o.level, SafetyLevel::kOk);
  EXPECT_DOUBLE_EQ(o.safe.linear, 0.3);
  EXPECT_DOUBLE_EQ(o.safe.angular, 0.2);
  EXPECT_TRUE(o.violations.empty());
}

TEST(Gate, EstopWinsOverEverything) {
  auto in = Healthy(0.3, 0.2);
  in.estop_latched = true;
  auto o = EvaluateGate(in, {});
  EXPECT_EQ(o.level, SafetyLevel::kEstop);
  EXPECT_DOUBLE_EQ(o.safe.linear, 0.0);
  EXPECT_DOUBLE_EQ(o.safe.angular, 0.0);
}

TEST(Gate, RejectsNan) {
  auto o = EvaluateGate(Healthy(NAN, 0.0), {});
  EXPECT_EQ(o.level, SafetyLevel::kBlocked);
  EXPECT_DOUBLE_EQ(o.safe.linear, 0.0);
  EXPECT_EQ(o.violations.at(0), "invalid_command");
}

TEST(Gate, LidarTimeoutIsFault) {
  auto in = Healthy(0.3, 0.0);
  in.scan_fresh = false;
  auto o = EvaluateGate(in, {});
  EXPECT_EQ(o.level, SafetyLevel::kFault);
  EXPECT_DOUBLE_EQ(o.safe.linear, 0.0);
}

TEST(Gate, StaleCommandStopsWithoutViolation) {
  auto in = Healthy(0.3, 0.3);
  in.command_fresh = false;
  auto o = EvaluateGate(in, {});
  EXPECT_EQ(o.level, SafetyLevel::kOk);
  EXPECT_DOUBLE_EQ(o.safe.linear, 0.0);
  EXPECT_DOUBLE_EQ(o.safe.angular, 0.0);
}

TEST(Gate, ClampsToLimits) {
  auto o = EvaluateGate(Healthy(2.0, -5.0), {});
  EXPECT_EQ(o.level, SafetyLevel::kLimited);
  EXPECT_DOUBLE_EQ(o.safe.linear, 0.5);
  EXPECT_DOUBLE_EQ(o.safe.angular, -1.5);
}

TEST(Gate, BlocksForwardButAllowsRotationAndReverse) {
  SafetyLimits lim;
  auto o = EvaluateGate(Healthy(0.3, 0.5, 0.2), lim);
  EXPECT_EQ(o.level, SafetyLevel::kBlocked);
  EXPECT_DOUBLE_EQ(o.safe.linear, 0.0);
  EXPECT_DOUBLE_EQ(o.safe.angular, 0.5);
  auto rev = EvaluateGate(Healthy(-0.2, 0.0, 0.2), lim);
  EXPECT_DOUBLE_EQ(rev.safe.linear, -0.2);
}

TEST(Gate, BlocksReverseOnRearObstacle) {
  auto o = EvaluateGate(Healthy(-0.2, 0.0, 5.0, 0.1), {});
  EXPECT_EQ(o.level, SafetyLevel::kBlocked);
  EXPECT_DOUBLE_EQ(o.safe.linear, 0.0);
}

TEST(Gate, SlowsDownProportionally) {
  SafetyLimits lim;  // stop 0.35, slow 0.9
  const double mid = (0.35 + 0.9) / 2;
  auto o = EvaluateGate(Healthy(0.4, 0.0, mid), lim);
  EXPECT_EQ(o.level, SafetyLevel::kLimited);
  EXPECT_NEAR(o.safe.linear, 0.2, 1e-9);
}

TEST(Gate, SlowdownHasFloor) {
  SafetyLimits lim;
  auto o = EvaluateGate(Healthy(0.4, 0.0, 0.36), lim);
  EXPECT_NEAR(o.safe.linear, 0.4 * lim.min_slow_scale, 1e-9);
}
