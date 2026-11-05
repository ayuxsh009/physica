// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

namespace physica_control {

struct PidGains {
  double kp = 0.0;
  double ki = 0.0;
  double kd = 0.0;
  double integral_limit = 1.0;  // |integral term contribution| clamp (anti-windup)
  double output_limit = 1.0;    // |output| clamp
};

// Textbook PID with integral clamping and derivative on error. The caller supplies the
// error (e.g. a wrapped heading error) so angle handling stays outside this class.
class PidController {
 public:
  explicit PidController(const PidGains& gains = {}) : gains_(gains) {}

  // dt in seconds; dt <= 0 returns the proportional term only and does not integrate.
  double Update(double error, double dt);
  void Reset();
  void set_gains(const PidGains& g) { gains_ = g; }
  const PidGains& gains() const { return gains_; }
  double integral() const { return integral_; }

 private:
  PidGains gains_;
  double integral_ = 0.0;
  double prev_error_ = 0.0;
  bool has_prev_ = false;
};

}  // namespace physica_control
