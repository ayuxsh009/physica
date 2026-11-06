// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "physica_control/velocity_limiter.hpp"

namespace physica_control {

// Values match RobotTelemetry::MODE_* and SetControlMode::MODE_*.
enum class ControlMode : std::uint8_t { kIdle = 0, kManual = 1, kAutonomous = 2, kExternal = 3 };
// Values match RobotCommand::SOURCE_*.
enum class CommandSource : std::uint8_t { kManual = 0, kAutonomy = 1, kExternal = 2 };

const char* ToString(ControlMode m);
std::optional<ControlMode> ModeFromInt(int v);
ControlMode ModeForSource(CommandSource s);

struct ArbiterCommand {
  CommandSource source = CommandSource::kManual;
  std::uint64_t id = 0;
  double linear = 0.0;
  double angular = 0.0;
  std::uint8_t priority = 0;
  double ttl_s = 0.0;  // <= 0 -> default ttl
};

// Mode-based arbitration (PLAN.md decision A4): only commands from the source matching the
// active mode are accepted. Commands expire after their TTL, measured on the caller's
// monotonic clock (arrival time), so publisher/subscriber clock differences don't matter.
class CommandArbiter {
 public:
  enum class Result { kAccepted, kWrongMode, kLowerPriority, kInvalid };

  explicit CommandArbiter(double default_ttl_s = 0.5, double max_ttl_s = 2.0)
      : default_ttl_s_(default_ttl_s), max_ttl_s_(max_ttl_s) {}

  Result Submit(const ArbiterCommand& cmd, double now_s);
  // Latest valid command of the active source, or nullopt (caller outputs zero).
  std::optional<Twist2D> Output(double now_s) const;
  // Returns the previous mode. Changing mode discards all held commands.
  ControlMode SetMode(ControlMode m);
  ControlMode mode() const { return mode_; }
  void Clear();

 private:
  struct Held {
    ArbiterCommand cmd;
    double received_s = 0.0;
    bool valid = false;
  };
  double EffectiveTtl(const ArbiterCommand& c) const;
  bool Expired(const Held& h, double now_s) const;

  double default_ttl_s_;
  double max_ttl_s_;
  ControlMode mode_ = ControlMode::kIdle;
  std::array<Held, 3> held_{};
};

}  // namespace physica_control
