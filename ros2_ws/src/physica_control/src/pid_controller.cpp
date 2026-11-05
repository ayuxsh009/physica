// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_control/pid_controller.hpp"

#include <algorithm>
#include <cmath>

namespace physica_control {

double PidController::Update(double error, double dt) {
  if (!std::isfinite(error)) return 0.0;
  double p = gains_.kp * error;
  if (dt <= 0.0) return std::clamp(p, -gains_.output_limit, gains_.output_limit);

  integral_ += error * dt;
  if (gains_.ki > 0.0) {
    const double max_i = gains_.integral_limit / gains_.ki;
    integral_ = std::clamp(integral_, -max_i, max_i);
  }
  const double d = has_prev_ ? (error - prev_error_) / dt : 0.0;
  prev_error_ = error;
  has_prev_ = true;
  const double out = p + gains_.ki * integral_ + gains_.kd * d;
  return std::clamp(out, -gains_.output_limit, gains_.output_limit);
}

void PidController::Reset() {
  integral_ = 0.0;
  prev_error_ = 0.0;
  has_prev_ = false;
}

}  // namespace physica_control
