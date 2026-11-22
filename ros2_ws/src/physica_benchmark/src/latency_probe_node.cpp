// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
//
// latency_probe: benchmark responder. Subscribes /physica/bench/ping (RobotCommand) and
// immediately republishes it on /physica/bench/pong.
//   - sent_monotonic_ns is preserved (sender's CLOCK_MONOTONIC at publish)
//   - header.stamp is overwritten with the probe's CLOCK_MONOTONIC at receipt
//     (benchmark-only convention), giving one-way latency = stamp - sent_monotonic_ns
//     and round-trip = sender receive time - sent_monotonic_ns.
// Parameter `reliable` selects RELIABLE vs BEST_EFFORT (QoS comparison scenario).
#include <time.h>

#include <memory>

#include <physica_interfaces/msg/robot_command.hpp>
#include <rclcpp/rclcpp.hpp>

using physica_interfaces::msg::RobotCommand;

class LatencyProbe : public rclcpp::Node {
 public:
  LatencyProbe() : Node("latency_probe") {
    const bool reliable = declare_parameter("reliable", true);
    const int depth = declare_parameter("depth", 100);
    rclcpp::QoS qos{rclcpp::KeepLast(depth)};
    if (reliable) qos.reliable(); else qos.best_effort();
    pub_ = create_publisher<RobotCommand>("/physica/bench/pong", qos);
    sub_ = create_subscription<RobotCommand>("/physica/bench/ping", qos, [this](RobotCommand::UniquePtr m) {
      timespec ts{};
      clock_gettime(CLOCK_MONOTONIC, &ts);
      m->header.stamp.sec = static_cast<int32_t>(ts.tv_sec);
      m->header.stamp.nanosec = static_cast<uint32_t>(ts.tv_nsec);
      pub_->publish(std::move(m));
    });
    RCLCPP_INFO(get_logger(), "latency_probe ready (%s, depth %d)", reliable ? "reliable" : "best_effort", depth);
  }

 private:
  rclcpp::Publisher<RobotCommand>::SharedPtr pub_;
  rclcpp::Subscription<RobotCommand>::SharedPtr sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LatencyProbe>());
  rclcpp::shutdown();
  return 0;
}
