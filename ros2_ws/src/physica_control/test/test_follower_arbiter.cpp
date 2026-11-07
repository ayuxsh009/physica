// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>

#include <cmath>

#include "physica_control/command_arbiter.hpp"
#include "physica_control/waypoint_follower.hpp"

using namespace physica_control;

namespace {
// Simple unicycle simulation for closed-loop follower tests.
void Step(Pose2D* p, const Twist2D& c, double dt) {
  p->x += c.linear * std::cos(p->theta) * dt;
  p->y += c.linear * std::sin(p->theta) * dt;
  p->theta = NormalizeAngle(p->theta + c.angular * dt);
}
}  // namespace

TEST(Follower, InactiveByDefault) {
  WaypointFollower f;
  auto out = f.Compute({}, 0.02);
  EXPECT_EQ(out.status, FollowerOutput::Status::kIdle);
  EXPECT_FALSE(f.SetPath({}));
}

TEST(Follower, RejectsNonFinitePath) {
  WaypointFollower f;
  EXPECT_FALSE(f.SetPath({{0, 0}, {NAN, 1}}));
}

TEST(Follower, ReachesGoalOnLShapedPath) {
  WaypointFollower f;
  ASSERT_TRUE(f.SetPath({{0, 0}, {2, 0}, {2, 2}}, 0.3));
  Pose2D p;
  double max_cte = 0;
  FollowerOutput out;
  for (int i = 0; i < 5000; ++i) {
    out = f.Compute(p, 0.02);
    if (out.status == FollowerOutput::Status::kSucceeded) break;
    max_cte = std::max(max_cte, out.cross_track_error);
    EXPECT_LE(out.command.linear, 0.3 + 1e-9);
    Step(&p, out.command, 0.02);
  }
  ASSERT_EQ(out.status, FollowerOutput::Status::kSucceeded);
  EXPECT_NEAR(p.x, 2.0, 0.2);
  EXPECT_NEAR(p.y, 2.0, 0.2);
  EXPECT_LT(max_cte, 0.4);  // carrot following cuts the corner by less than lookahead
  EXPECT_FALSE(f.active());
}

TEST(Follower, TurnsInPlaceWhenGoalBehind) {
  WaypointFollower f;
  f.SetPath({{-2, 0}});
  Pose2D p;  // facing +x, goal at -x
  auto out = f.Compute(p, 0.02);
  EXPECT_DOUBLE_EQ(out.command.linear, 0.0);
  EXPECT_NE(out.command.angular, 0.0);
}

TEST(Follower, AlreadyAtGoal) {
  WaypointFollower f;
  f.SetPath({{0.05, 0.0}});
  EXPECT_EQ(f.Compute({}, 0.02).status, FollowerOutput::Status::kSucceeded);
}

TEST(Arbiter, IdleRejectsEverything) {
  CommandArbiter a;
  EXPECT_EQ(a.Submit({CommandSource::kManual, 1, 0.1, 0, 0, 0}, 0.0),
            CommandArbiter::Result::kWrongMode);
  EXPECT_FALSE(a.Output(0.0).has_value());
}

TEST(Arbiter, AcceptsOnlyMatchingSource) {
  CommandArbiter a;
  a.SetMode(ControlMode::kManual);
  EXPECT_EQ(a.Submit({CommandSource::kExternal, 1, 0.3, 0, 0, 0}, 0.0),
            CommandArbiter::Result::kWrongMode);
  EXPECT_EQ(a.Submit({CommandSource::kManual, 1, 0.2, 0.1, 0, 0}, 0.0),
            CommandArbiter::Result::kAccepted);
  auto out = a.Output(0.1);
  ASSERT_TRUE(out);
  EXPECT_DOUBLE_EQ(out->linear, 0.2);
}

TEST(Arbiter, CommandExpiresAfterTtl) {
  CommandArbiter a(0.5);
  a.SetMode(ControlMode::kExternal);
  a.Submit({CommandSource::kExternal, 1, 0.2, 0, 0, 0.2}, 10.0);
  EXPECT_TRUE(a.Output(10.19));
  EXPECT_FALSE(a.Output(10.21));
  a.Submit({CommandSource::kExternal, 2, 0.2, 0, 0, 0.0}, 20.0);  // default ttl 0.5
  EXPECT_TRUE(a.Output(20.49));
  EXPECT_FALSE(a.Output(20.51));
}

TEST(Arbiter, TtlCappedAtMax) {
  CommandArbiter a(0.5, 2.0);
  a.SetMode(ControlMode::kManual);
  a.Submit({CommandSource::kManual, 1, 0.2, 0, 0, 100.0}, 0.0);
  EXPECT_FALSE(a.Output(2.1));
}

TEST(Arbiter, PriorityTieBreakWithinSource) {
  CommandArbiter a(1.0);
  a.SetMode(ControlMode::kExternal);
  a.Submit({CommandSource::kExternal, 1, 0.1, 0, 5, 0}, 0.0);
  EXPECT_EQ(a.Submit({CommandSource::kExternal, 2, 0.4, 0, 1, 0}, 0.1),
            CommandArbiter::Result::kLowerPriority);
  EXPECT_DOUBLE_EQ(a.Output(0.2)->linear, 0.1);
  // once the high-priority command expires, lower priority is accepted
  EXPECT_EQ(a.Submit({CommandSource::kExternal, 3, 0.4, 0, 1, 0}, 1.5),
            CommandArbiter::Result::kAccepted);
}

TEST(Arbiter, ModeChangeClearsHeldCommands) {
  CommandArbiter a;
  a.SetMode(ControlMode::kManual);
  a.Submit({CommandSource::kManual, 1, 0.2, 0, 0, 0}, 0.0);
  EXPECT_EQ(a.SetMode(ControlMode::kExternal), ControlMode::kManual);
  a.SetMode(ControlMode::kManual);
  EXPECT_FALSE(a.Output(0.01));
}

TEST(Arbiter, RejectsNonFinite) {
  CommandArbiter a;
  a.SetMode(ControlMode::kManual);
  EXPECT_EQ(a.Submit({CommandSource::kManual, 1, INFINITY, 0, 0, 0}, 0.0),
            CommandArbiter::Result::kInvalid);
}

TEST(Arbiter, ModeFromInt) {
  EXPECT_EQ(ModeFromInt(2), ControlMode::kAutonomous);
  EXPECT_FALSE(ModeFromInt(4));
  EXPECT_FALSE(ModeFromInt(-1));
}
