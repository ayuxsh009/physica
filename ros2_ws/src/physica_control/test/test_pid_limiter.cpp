// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "physica_control/pid_controller.hpp"
#include "physica_control/velocity_limiter.hpp"

using namespace physica_control;

TEST(Pid, ProportionalOnly) {
  PidController pid({2.0, 0.0, 0.0, 1.0, 10.0});
  EXPECT_DOUBLE_EQ(pid.Update(0.5, 0.1), 1.0);
}

TEST(Pid, OutputClamped) {
  PidController pid({100.0, 0.0, 0.0, 1.0, 1.5});
  EXPECT_DOUBLE_EQ(pid.Update(1.0, 0.1), 1.5);
  EXPECT_DOUBLE_EQ(pid.Update(-1.0, 0.1), -1.5);
}

TEST(Pid, IntegralAccumulatesAndIsClamped) {
  PidController pid({0.0, 1.0, 0.0, 0.3, 10.0});
  EXPECT_NEAR(pid.Update(1.0, 0.1), 0.1, 1e-12);
  EXPECT_NEAR(pid.Update(1.0, 0.1), 0.2, 1e-12);
  for (int i = 0; i < 100; ++i) pid.Update(1.0, 0.1);
  EXPECT_NEAR(pid.Update(1.0, 0.1), 0.3, 1e-12);  // anti-windup
}

TEST(Pid, DerivativeOnErrorChange) {
  PidController pid({0.0, 0.0, 1.0, 1.0, 100.0});
  EXPECT_DOUBLE_EQ(pid.Update(0.0, 0.1), 0.0);  // no previous sample
  EXPECT_NEAR(pid.Update(1.0, 0.1), 10.0, 1e-9);
}

TEST(Pid, NonFiniteAndZeroDt) {
  PidController pid({1.0, 1.0, 1.0, 1.0, 10.0});
  EXPECT_EQ(pid.Update(std::numeric_limits<double>::quiet_NaN(), 0.1), 0.0);
  EXPECT_DOUBLE_EQ(pid.Update(0.5, 0.0), 0.5);
  EXPECT_DOUBLE_EQ(pid.integral(), 0.0);
}

TEST(Limiter, ClampsToMax) {
  VelocityLimiter lim({0.5, 1.0, 100.0, 100.0, 100.0});
  auto out = lim.Limit({2.0, -3.0}, 1.0);
  EXPECT_DOUBLE_EQ(out.linear, 0.5);
  EXPECT_DOUBLE_EQ(out.angular, -1.0);
}

TEST(Limiter, RampsWithAcceleration) {
  VelocityLimiter lim({1.0, 2.0, 0.5, 2.0, 1.0});
  EXPECT_NEAR(lim.Limit({1.0, 0.0}, 0.1).linear, 0.05, 1e-12);
  EXPECT_NEAR(lim.Limit({1.0, 0.0}, 0.1).linear, 0.10, 1e-12);
}

TEST(Limiter, DeceleratesFasterThanAccelerates) {
  VelocityLimiter lim({1.0, 2.0, 0.5, 2.0, 1.0});
  lim.Reset({1.0, 0.0});
  EXPECT_NEAR(lim.Limit({0.0, 0.0}, 0.1).linear, 0.8, 1e-12);
}

TEST(Limiter, ReversalUsesAccelLimitAfterZero) {
  VelocityLimiter lim({1.0, 2.0, 0.5, 2.0, 1.0});
  lim.Reset({0.05, 0.0});
  // target crosses zero: not "slowing", accel limit 0.5*0.1=0.05 applies
  EXPECT_NEAR(lim.Limit({-1.0, 0.0}, 0.1).linear, 0.0, 1e-12);
}

TEST(Limiter, NanTargetTreatedAsZero) {
  VelocityLimiter lim({1.0, 2.0, 10.0, 10.0, 10.0});
  lim.Reset({0.5, 0.0});
  auto out = lim.Limit({std::numeric_limits<double>::quiet_NaN(), 0.0}, 1.0);
  EXPECT_DOUBLE_EQ(out.linear, 0.0);
}
