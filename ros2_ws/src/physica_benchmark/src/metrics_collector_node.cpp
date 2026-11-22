// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
//
// metrics_collector: once per second publishes PerformanceMetrics (cpu_percent, memory_mb)
// for every Physica / Gazebo process found in /proc, so the dashboard and benchmarks can
// show resource usage per component. Control-loop and latency metrics come from the nodes
// themselves (motion_controller publishes its own PerformanceMetrics).
#include <chrono>
#include <memory>

#include <physica_interfaces/msg/performance_metrics.hpp>
#include <rclcpp/rclcpp.hpp>

#include "physica_benchmark/proc_sampler.hpp"

using physica_interfaces::msg::PerformanceMetrics;

class MetricsCollector : public rclcpp::Node {
 public:
  MetricsCollector()
      : Node("metrics_collector"),
        sampler_(declare_parameter<std::vector<std::string>>(
            "process_patterns",
            {"motion_controller", "safety_controller", "diff_drive_driver", "network_gateway",
             "perception_node", "lidar_node", "autonomy_node", "gz sim", "parameter_bridge",
             "uvicorn", "metrics_collector"})) {
    pub_ = create_publisher<PerformanceMetrics>("/physica/metrics", rclcpp::QoS(50).reliable());
    timer_ = create_wall_timer(std::chrono::seconds(1), [this] { Tick(); });
  }

 private:
  void Tick() {
    const double now_s =
        std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
    for (const auto& s : sampler_.Sample(now_s)) {
      PerformanceMetrics m;
      m.header.stamp = now();
      m.node_name = "proc:" + s.name;
      m.cpu_percent = static_cast<float>(s.cpu_percent);
      m.memory_mb = static_cast<float>(s.rss_mb);
      pub_->publish(m);
    }
  }
  physica_benchmark::ProcSampler sampler_;
  rclcpp::Publisher<PerformanceMetrics>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MetricsCollector>());
  rclcpp::shutdown();
  return 0;
}
