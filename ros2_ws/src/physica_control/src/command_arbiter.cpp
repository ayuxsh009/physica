// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_control/command_arbiter.hpp"

#include <algorithm>
#include <cmath>

namespace physica_control {

const char* ToString(ControlMode m) {
  switch (m) {
    case ControlMode::kIdle: return "IDLE";
    case ControlMode::kManual: return "MANUAL";
    case ControlMode::kAutonomous: return "AUTONOMOUS";
    case ControlMode::kExternal: return "EXTERNAL";
  }
  return "UNKNOWN";
}

std::optional<ControlMode> ModeFromInt(int v) {
  if (v < 0 || v > 3) return std::nullopt;
  return static_cast<ControlMode>(v);
}

ControlMode ModeForSource(CommandSource s) {
  switch (s) {
    case CommandSource::kManual: return ControlMode::kManual;
    case CommandSource::kAutonomy: return ControlMode::kAutonomous;
    case CommandSource::kExternal: return ControlMode::kExternal;
  }
  return ControlMode::kIdle;
}

double CommandArbiter::EffectiveTtl(const ArbiterCommand& c) const {
  return c.ttl_s > 0.0 ? std::min<double>(c.ttl_s, max_ttl_s_) : default_ttl_s_;
}

bool CommandArbiter::Expired(const Held& h, double now_s) const {
  return !h.valid || (now_s - h.received_s) > EffectiveTtl(h.cmd);
}

CommandArbiter::Result CommandArbiter::Submit(const ArbiterCommand& cmd, double now_s) {
  const auto s = static_cast<std::size_t>(cmd.source);
  if (s >= held_.size() || !std::isfinite(cmd.linear) || !std::isfinite(cmd.angular) ||
      !std::isfinite(cmd.ttl_s)) {
    return Result::kInvalid;
  }
  if (ModeForSource(cmd.source) != mode_) return Result::kWrongMode;
  Held& h = held_[s];
  if (!Expired(h, now_s) && cmd.priority < h.cmd.priority) return Result::kLowerPriority;
  h.cmd = cmd;
  h.received_s = now_s;
  h.valid = true;
  return Result::kAccepted;
}

std::optional<Twist2D> CommandArbiter::Output(double now_s) const {
  if (mode_ == ControlMode::kIdle) return std::nullopt;
  std::size_t s = 0;
  switch (mode_) {
    case ControlMode::kManual: s = 0; break;
    case ControlMode::kAutonomous: s = 1; break;
    case ControlMode::kExternal: s = 2; break;
    default: return std::nullopt;
  }
  const Held& h = held_[s];
  if (Expired(h, now_s)) return std::nullopt;
  return Twist2D{h.cmd.linear, h.cmd.angular};
}

ControlMode CommandArbiter::SetMode(ControlMode m) {
  const ControlMode prev = mode_;
  if (m != mode_) Clear();
  mode_ = m;
  return prev;
}

void CommandArbiter::Clear() {
  for (auto& h : held_) h = Held{};
}

}  // namespace physica_control
