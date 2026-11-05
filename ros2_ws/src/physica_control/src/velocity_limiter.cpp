// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_control/velocity_limiter.hpp"

#include <algorithm>
#include <cmath>

namespace physica_control {
namespace {

double Ramp(double current, double target, double accel, double decel, double dt) {
  const double delta = target - current;
  // "Slowing down" = moving toward zero magnitude without crossing it.
  const bool slowing = (std::abs(target) < std::abs(current)) && (target * current >= 0.0);
  const double max_step = (slowing ? decel : accel) * dt;
  return current + std::clamp(delta, -max_step, max_step);
}

}  // namespace

Twist2D VelocityLimiter::Limit(const Twist2D& target, double dt) {
  Twist2D t{std::isfinite(target.linear) ? target.linear : 0.0,
            std::isfinite(target.angular) ? target.angular : 0.0};
  t.linear = std::clamp(t.linear, -limits_.max_linear, limits_.max_linear);
  t.angular = std::clamp(t.angular, -limits_.max_angular, limits_.max_angular);
  if (dt <= 0.0) return last_;
  last_.linear = Ramp(last_.linear, t.linear, limits_.max_linear_accel, limits_.max_linear_decel, dt);
  last_.angular =
      Ramp(last_.angular, t.angular, limits_.max_angular_accel, limits_.max_angular_accel, dt);
  return last_;
}

}  // namespace physica_control
