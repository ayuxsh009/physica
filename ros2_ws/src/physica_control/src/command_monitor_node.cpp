// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
//
// Phase 1 node: subscribes to RobotCommand streams and reports sequence integrity and
// same-host one-way latency. It does not actuate anything. In Phase 2 its stats logic is
// reused by motion_controller.
#include <time.h>

#include <array>
#include <memory>
#include <string>

#include <physica_interfaces/msg/robot_command.hpp>
#include <rclcpp/rclcpp.hpp>

#include "physica_control/command_stats.hpp"
#include "physica_control/qos.hpp"

namespace {

std::uint64_t MonotonicNowNs() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL +
         static_cast<std::uint64_t>(ts.tv_nsec);
}

const char* SourceName(std::uint8_t s) {
  using Cmd = physica_interfaces::msg::RobotCommand;
  switch (s) {
    case Cmd::SOURCE_MANUAL: return "manual";
    case Cmd::SOURCE_AUTONOMY: return "autonomy";
    case Cmd::SOURCE_EXTERNAL: return "external";
    default: return "unknown";
  }
}

}  // namespace

class CommandMonitorNode : public rclcpp::Node {
 public:
  using Cmd = physica_interfaces::msg::RobotCommand;

  CommandMonitorNode() : Node("command_monitor") {
    const double report_period_s = declare_parameter("report_period_s", 1.0);
    log_every_command_ = declare_parameter("log_every_command", false);

    static constexpr std::array<const char*, 3> kTopics = {
        "/physica/cmd/manual", "/physica/cmd/autonomy", "/physica/cmd/external"};

    rclcpp::SubscriptionOptions opts;
    opts.event_callbacks.deadline_callback = [this](rclcpp::QOSDeadlineRequestedInfo& info) {
      RCLCPP_DEBUG(get_logger(), "command deadline missed (total %d)", info.total_count);
    };
    for (std::size_t i = 0; i < kTopics.size(); ++i) {
      subs_[i] = create_subscription<Cmd>(
          kTopics[i], physica_control::CommandQos(),
          [this, i](Cmd::ConstSharedPtr msg) { OnCommand(i, *msg); }, opts);
    }

    report_timer_ = create_wall_timer(std::chrono::duration<double>(report_period_s),
                                      [this] { Report(); });
    RCLCPP_INFO(get_logger(), "command_monitor ready, listening on /physica/cmd/*");
  }

 private:
  void OnCommand(std::size_t topic_index, const Cmd& msg) {
    const std::uint64_t now = MonotonicNowNs();
    auto& stats = stats_[topic_index];
    const auto outcome = stats.Record(msg.command_id, msg.sent_monotonic_ns, now);
    if (stats.received() == 1 || log_every_command_) {
      RCLCPP_INFO(get_logger(), "received command_id=%lu source=%s linear_x=%.3f angular_z=%.3f",
                  static_cast<unsigned long>(msg.command_id), SourceName(msg.source),
                  msg.linear_x, msg.angular_z);
    }
    if (outcome == physica_control::CommandStats::Outcome::kGap) {
      RCLCPP_WARN(get_logger(), "gap before command_id=%lu (missing so far: %lu)",
                  static_cast<unsigned long>(msg.command_id),
                  static_cast<unsigned long>(stats.missing()));
    }
  }

  void Report() {
    static constexpr std::array<const char*, 3> kNames = {"manual", "autonomy", "external"};
    for (std::size_t i = 0; i < stats_.size(); ++i) {
      const auto& s = stats_[i];
      if (s.received() == 0) continue;
      const auto lat = s.latency();
      RCLCPP_INFO(get_logger(),
                  "[%s] received=%lu missing=%lu dup=%lu reordered=%lu latency_ms "
                  "mean=%.3f min=%.3f max=%.3f (n=%lu)",
                  kNames[i], static_cast<unsigned long>(s.received()),
                  static_cast<unsigned long>(s.missing()),
                  static_cast<unsigned long>(s.duplicates()),
                  static_cast<unsigned long>(s.reordered()), lat.mean_ms, lat.min_ms,
                  lat.max_ms, static_cast<unsigned long>(lat.samples));
    }
  }

  bool log_every_command_ = false;
  std::array<rclcpp::Subscription<Cmd>::SharedPtr, 3> subs_;
  std::array<physica_control::CommandStats, 3> stats_;
  rclcpp::TimerBase::SharedPtr report_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CommandMonitorNode>());
  rclcpp::shutdown();
  return 0;
}
