// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

namespace physica_control {

struct VelocityLimits {
  double max_linear = 0.5;         // m/s (forward and reverse)
  double max_angular = 1.5;        // rad/s
  double max_linear_accel = 0.8;   // m/s^2 when speeding up
  double max_linear_decel = 1.5;   // m/s^2 when slowing down (toward zero)
  double max_angular_accel = 3.0;  // rad/s^2
};

struct Twist2D {
  double linear = 0.0;
  double angular = 0.0;
};

// Clamps velocity and ramps it with separate acceleration / deceleration limits.
class VelocityLimiter {
 public:
  explicit VelocityLimiter(const VelocityLimits& limits = {}) : limits_(limits) {}

  Twist2D Limit(const Twist2D& target, double dt);
  void Reset(const Twist2D& current = {}) { last_ = current; }
  const Twist2D& last() const { return last_; }
  void set_limits(const VelocityLimits& l) { limits_ = l; }
  const VelocityLimits& limits() const { return limits_; }

 private:
  VelocityLimits limits_;
  Twist2D last_;
};

}  // namespace physica_control
