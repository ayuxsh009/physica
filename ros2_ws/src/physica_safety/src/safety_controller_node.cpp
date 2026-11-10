// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
//
// safety_controller: the only node that publishes /physica/cmd_vel/safe, which is the only
// input of diff_drive_driver (PLAN.md decision A1).
//
//   /physica/cmd_vel/request (TwistStamped) --+
//   /scan (LaserScan)                        --+--> EvaluateGate --> /physica/cmd_vel/safe
//   e-stop latch (services)                  --+                 --> /physica/safety/status
//
// All timeouts use the steady (monotonic wall) clock, independent of use_sim_time.
#include <chrono>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <physica_interfaces/msg/safety_status.hpp>
#include <physica_interfaces/srv/emergency_stop.hpp>
#include <physica_interfaces/srv/reset_robot.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include "physica_safety/safety_core.hpp"

using namespace std::chrono_literals;
using physica_interfaces::msg::SafetyStatus;
using physica_interfaces::srv::EmergencyStop;
using physica_interfaces::srv::ResetRobot;
namespace ps = physica_safety;

namespace {
double SteadyNow() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
      .count();
}
}  // namespace

class SafetyController : public rclcpp::Node {
 public:
  SafetyController()
      : Node("safety_controller"),
        cmd_watchdog_(declare_parameter("command_timeout_s", 0.5), SteadyNow()),
        scan_watchdog_(declare_parameter("scan_timeout_s", 0.6), SteadyNow()) {
    limits_.max_linear = declare_parameter("max_linear", 0.5);
    limits_.max_angular = declare_parameter("max_angular", 1.5);
    limits_.stop_distance = declare_parameter("stop_distance", 0.35);
    limits_.slow_distance = declare_parameter("slow_distance", 0.9);
    limits_.robot_half_width = declare_parameter("corridor_half_width", 0.22);
    limits_.min_slow_scale = declare_parameter("min_slow_scale", 0.2);
    lidar_offset_x_ = declare_parameter("lidar_offset_x", 0.0);
    require_scan_ = declare_parameter("require_scan", true);
    const double rate = declare_parameter("rate_hz", 50.0);

    const auto cmd_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().durability_volatile();
    const auto status_qos = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();

    safe_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("/physica/cmd_vel/safe", cmd_qos);
    status_pub_ = create_publisher<SafetyStatus>("/physica/safety/status", status_qos);

    cmd_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "/physica/cmd_vel/request", cmd_qos, [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
          {
            std::lock_guard<std::mutex> lk(mutex_);
            requested_ = {m->twist.linear.x, m->twist.angular.z};
            cmd_watchdog_.Feed(SteadyNow());
          }
          Tick(true);  // event-driven: gate and forward immediately
        });
    scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
        "/scan", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::LaserScan::ConstSharedPtr m) {
          auto d = ps::AnalyzeScan(m->ranges, m->angle_min, m->angle_increment, m->range_min,
                                   m->range_max, limits_.robot_half_width, lidar_offset_x_);
          std::lock_guard<std::mutex> lk(mutex_);
          distances_ = d;
          scan_watchdog_.Feed(SteadyNow());
        });

    estop_srv_ = create_service<EmergencyStop>(
        "/physica/emergency_stop",
        [this](const EmergencyStop::Request::SharedPtr req, EmergencyStop::Response::SharedPtr res) {
          {
            std::lock_guard<std::mutex> lk(mutex_);
            estop_.Trigger(req->reason);
          }
          Tick(true);  // act immediately, don't wait for the next timer period
          RCLCPP_WARN(get_logger(), "EMERGENCY STOP latched: %s", req->reason.c_str());
          res->success = true;
          res->message = "emergency stop latched";
        });
    reset_srv_ = create_service<ResetRobot>(
        "/physica/reset_robot",
        [this](const ResetRobot::Request::SharedPtr req, ResetRobot::Response::SharedPtr res) {
          std::lock_guard<std::mutex> lk(mutex_);
          if (!req->clear_estop) {
            res->success = !estop_.latched();
            res->message = estop_.latched() ? "estop latched; set clear_estop=true to clear"
                                            : "nothing to reset";
            return;
          }
          if (!estop_.Reset(req->confirmation)) {
            res->success = false;
            res->message = "confirmation must be exactly \"RESET\"";
            return;
          }
          // Require a fresh command after reset: a command from before the e-stop must not
          // resume motion.
          cmd_watchdog_.Reset(SteadyNow() - cmd_watchdog_.timeout() - 1.0);
          requested_ = {};
          res->success = true;
          res->message = "emergency stop cleared";
          RCLCPP_INFO(get_logger(), "emergency stop cleared by reset");
        });

    period_s_ = 1.0 / rate;
    // Timer = watchdogs + keep-alive output when no request arrived during the last period.
    timer_ = create_wall_timer(std::chrono::duration<double>(period_s_), [this] { Tick(false); });
    RCLCPP_INFO(get_logger(), "safety_controller ready (max %.2f m/s, %.2f rad/s, stop at %.2f m)",
                limits_.max_linear, limits_.max_angular, limits_.stop_distance);
  }

 private:
  void Tick(bool event) {
    ps::GateOutput out;
    ps::CorridorDistances dist;
    bool latched;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      const double now = SteadyNow();
      if (!event && now - last_tick_s_ < 0.75 * period_s_) return;
      last_tick_s_ = now;
      ps::GateInput in;
      in.requested = requested_;
      in.command_fresh = cmd_watchdog_.ever_fed() && !cmd_watchdog_.Expired(now);
      in.scan_fresh = !require_scan_ || (scan_watchdog_.ever_fed() && !scan_watchdog_.Expired(now));
      in.distances = require_scan_ ? distances_ : ps::CorridorDistances{};
      if (!require_scan_) in.distances.valid = true;
      in.estop_latched = estop_.latched();
      out = ps::EvaluateGate(in, limits_);
      // A moving command that silently disappears is worth reporting.
      if (!in.command_fresh && cmd_watchdog_.ever_fed() &&
          (requested_.linear != 0.0 || requested_.angular != 0.0)) {
        out.violations.push_back("command_timeout");
        requested_ = {};
      }
      dist = distances_;
      latched = estop_.latched();
    }

    geometry_msgs::msg::TwistStamped safe;
    safe.header.stamp = now();
    safe.header.frame_id = "base_link";
    safe.twist.linear.x = out.safe.linear;
    safe.twist.angular.z = out.safe.angular;
    safe_pub_->publish(safe);

    const auto steady = std::chrono::steady_clock::now();
    const bool changed = out.level != last_level_ || out.violations != last_violations_;
    if (changed || steady - last_status_pub_ > 200ms) {
      SafetyStatus st;
      st.header.stamp = safe.header.stamp;
      st.level = static_cast<uint8_t>(out.level);
      st.active_violations = out.violations;
      st.min_obstacle_distance = dist.valid ? static_cast<float>(dist.closest) : -1.0f;
      st.estop_latched = latched;
      status_pub_->publish(st);
      last_status_pub_ = steady;
      if (changed) {
        RCLCPP_INFO(get_logger(), "safety level %s%s%s", ps::ToString(out.level),
                    out.violations.empty() ? "" : " violations: ",
                    Join(out.violations).c_str());
      }
      last_level_ = out.level;
      last_violations_ = out.violations;
    }
  }

  static std::string Join(const std::vector<std::string>& v) {
    std::string s;
    for (const auto& x : v) s += (s.empty() ? "" : ",") + x;
    return s;
  }

  std::mutex mutex_;
  ps::SafetyLimits limits_;
  ps::EmergencyStopLatch estop_;
  ps::Watchdog cmd_watchdog_;
  ps::Watchdog scan_watchdog_;
  ps::Velocity requested_;
  ps::CorridorDistances distances_;
  double lidar_offset_x_ = 0.0;
  bool require_scan_ = true;
  double period_s_ = 0.02, last_tick_s_ = -1e9;

  ps::SafetyLevel last_level_ = ps::SafetyLevel::kOk;
  std::vector<std::string> last_violations_{"__init__"};
  std::chrono::steady_clock::time_point last_status_pub_{};

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr safe_pub_;
  rclcpp::Publisher<SafetyStatus>::SharedPtr status_pub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Service<EmergencyStop>::SharedPtr estop_srv_;
  rclcpp::Service<ResetRobot>::SharedPtr reset_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SafetyController>());
  rclcpp::shutdown();
  return 0;
}
