// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
//
// motion_controller: arbitration between manual / autonomy / external commands, path
// following (FollowPath action), acceleration limiting. Output: /physica/cmd_vel/request,
// which safety_controller gates before anything reaches the wheels.
//
// Threading (PLAN.md A3): ROS callbacks run in the executor thread and only write shared
// state under `mutex_`; the control law runs in a dedicated PeriodicLoop thread.
#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <physica_interfaces/action/follow_path.hpp>
#include <physica_interfaces/msg/performance_metrics.hpp>
#include <physica_interfaces/msg/robot_command.hpp>
#include <physica_interfaces/msg/robot_telemetry.hpp>
#include <physica_interfaces/msg/safety_status.hpp>
#include <physica_interfaces/srv/set_control_mode.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/string.hpp>

#include "physica_control/command_arbiter.hpp"
#include "physica_control/command_stats.hpp"
#include "physica_control/periodic_loop.hpp"
#include "physica_control/process_stats.hpp"
#include "physica_control/qos.hpp"
#include "physica_control/time_utils.hpp"
#include "physica_control/velocity_limiter.hpp"
#include "physica_control/waypoint_follower.hpp"

namespace pc = physica_control;
using physica_interfaces::action::FollowPath;
using physica_interfaces::msg::PerformanceMetrics;
using physica_interfaces::msg::RobotCommand;
using physica_interfaces::msg::RobotTelemetry;
using physica_interfaces::msg::SafetyStatus;
using physica_interfaces::srv::SetControlMode;
using GoalHandle = rclcpp_action::ServerGoalHandle<FollowPath>;

class MotionController : public rclcpp::Node {
 public:
  MotionController() : Node("motion_controller") {
    robot_id_ = declare_parameter("robot_id", "physica_bot_1");
    const double rate = declare_parameter("rate_hz", 50.0);
    telemetry_every_ = std::max<int>(1, static_cast<int>(rate / declare_parameter("telemetry_rate_hz", 10.0)));
    metrics_every_ = std::max<int>(1, static_cast<int>(rate / declare_parameter("metrics_rate_hz", 1.0)));

    pc::VelocityLimits lim;
    lim.max_linear = declare_parameter("max_linear", 0.5);
    lim.max_angular = declare_parameter("max_angular", 1.5);
    lim.max_linear_accel = declare_parameter("max_linear_accel", 0.8);
    lim.max_linear_decel = declare_parameter("max_linear_decel", 1.5);
    lim.max_angular_accel = declare_parameter("max_angular_accel", 3.0);
    limiter_.set_limits(lim);

    pc::WaypointFollowerConfig fc;
    fc.lookahead = declare_parameter("lookahead", 0.4);
    fc.max_speed = declare_parameter("path_max_speed", 0.35);
    fc.goal_tolerance = declare_parameter("goal_tolerance", 0.15);
    fc.rotate_in_place_angle = declare_parameter("rotate_in_place_angle", 0.9);
    fc.slowdown_distance = declare_parameter("slowdown_distance", 0.6);
    fc.heading_pid.kp = declare_parameter("heading_kp", 2.0);
    fc.heading_pid.ki = declare_parameter("heading_ki", 0.0);
    fc.heading_pid.kd = declare_parameter("heading_kd", 0.1);
    fc.heading_pid.output_limit = lim.max_angular;
    follower_ = pc::WaypointFollower(fc);

    arbiter_ = pc::CommandArbiter(declare_parameter("default_command_ttl_s", 0.5),
                                  declare_parameter("max_command_ttl_s", 2.0));
    const int initial_mode = declare_parameter("initial_mode", 0);
    if (auto m = pc::ModeFromInt(initial_mode)) arbiter_.SetMode(*m);

    request_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>(
        "/physica/cmd_vel/request", rclcpp::QoS(rclcpp::KeepLast(1)).reliable());
    telemetry_pub_ = create_publisher<RobotTelemetry>(
        "/physica/telemetry", rclcpp::QoS(rclcpp::KeepLast(10)).best_effort());
    metrics_pub_ = create_publisher<PerformanceMetrics>(
        "/physica/metrics", rclcpp::QoS(rclcpp::KeepLast(10)).reliable());

    static constexpr std::array<const char*, 3> kTopics = {
        "/physica/cmd/manual", "/physica/cmd/autonomy", "/physica/cmd/external"};
    for (std::size_t i = 0; i < kTopics.size(); ++i) {
      cmd_subs_[i] = create_subscription<RobotCommand>(
          kTopics[i], pc::CommandQos(), [this, i](RobotCommand::ConstSharedPtr m) { OnCommand(i, *m); });
    }
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "/odom", rclcpp::QoS(rclcpp::KeepLast(5)).best_effort(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {
          const auto& q = m->pose.pose.orientation;
          std::lock_guard<std::mutex> lk(mutex_);
          pose_.x = m->pose.pose.position.x;
          pose_.y = m->pose.pose.position.y;
          pose_.theta = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
          meas_linear_ = m->twist.twist.linear.x;
          meas_angular_ = m->twist.twist.angular.z;
          have_odom_ = true;
        });
    safety_sub_ = create_subscription<SafetyStatus>(
        "/physica/safety/status", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
        [this](SafetyStatus::ConstSharedPtr m) { OnSafety(*m); });
    autonomy_state_sub_ = create_subscription<std_msgs::msg::String>(
        "/physica/autonomy/state", rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
        [this](std_msgs::msg::String::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(mutex_);
          autonomy_state_ = m->data;
        });

    mode_srv_ = create_service<SetControlMode>(
        "/physica/set_control_mode",
        [this](const SetControlMode::Request::SharedPtr req, SetControlMode::Response::SharedPtr res) {
          auto m = pc::ModeFromInt(req->mode);
          std::lock_guard<std::mutex> lk(mutex_);
          res->previous_mode = static_cast<uint8_t>(arbiter_.mode());
          if (!m) {
            res->success = false;
            res->message = "invalid mode " + std::to_string(req->mode);
            return;
          }
          if (estop_latched_ && *m != pc::ControlMode::kIdle) {
            res->success = false;
            res->message = "emergency stop latched; reset first";
            return;
          }
          arbiter_.SetMode(*m);
          if (*m != pc::ControlMode::kAutonomous) AbortGoalLocked("control mode changed");
          res->success = true;
          res->message = std::string("mode ") + pc::ToString(*m);
          RCLCPP_INFO(get_logger(), "control mode %s -> %s",
                      pc::ToString(static_cast<pc::ControlMode>(res->previous_mode)), pc::ToString(*m));
        });

    action_server_ = rclcpp_action::create_server<FollowPath>(
        this, "/physica/follow_path",
        [this](const rclcpp_action::GoalUUID&, std::shared_ptr<const FollowPath::Goal> goal) {
          std::lock_guard<std::mutex> lk(mutex_);
          if (arbiter_.mode() != pc::ControlMode::kAutonomous) {
            RCLCPP_WARN(get_logger(), "FollowPath rejected: mode is %s, not AUTONOMOUS",
                        pc::ToString(arbiter_.mode()));
            return rclcpp_action::GoalResponse::REJECT;
          }
          if (estop_latched_ || goal->path.poses.empty()) return rclcpp_action::GoalResponse::REJECT;
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        },
        [this](std::shared_ptr<GoalHandle>) { return rclcpp_action::CancelResponse::ACCEPT; },
        [this](std::shared_ptr<GoalHandle> gh) {
          std::vector<pc::Point2D> pts;
          for (const auto& p : gh->get_goal()->path.poses) pts.push_back({p.pose.position.x, p.pose.position.y});
          std::lock_guard<std::mutex> lk(mutex_);
          AbortGoalLocked("preempted by a new path");
          if (!follower_.SetPath(pts, gh->get_goal()->max_speed)) {
            auto r = std::make_shared<FollowPath::Result>();
            r->success = false;
            r->reason = "invalid path";
            gh->abort(r);
            return;
          }
          goal_ = gh;
          RCLCPP_INFO(get_logger(), "following path with %zu points", pts.size());
        });

    loop_ = std::make_unique<pc::PeriodicLoop>(rate, [this](double dt) { ControlStep(dt); });
    loop_->Start();
    RCLCPP_INFO(get_logger(), "motion_controller ready at %.0f Hz, mode %s", rate,
                pc::ToString(arbiter_.mode()));
  }

  ~MotionController() override {
    if (loop_) loop_->Stop();
  }

 private:
  void OnCommand(std::size_t idx, const RobotCommand& m) {
    const std::uint64_t now_ns = pc::MonotonicNowNs();
    std::lock_guard<std::mutex> lk(mutex_);
    cmd_stats_[idx].Record(m.command_id, m.sent_monotonic_ns, now_ns);
    if (m.sent_monotonic_ns != 0 && now_ns >= m.sent_monotonic_ns) {
      latencies_ms_.push_back((now_ns - m.sent_monotonic_ns) / 1e6);
      if (latencies_ms_.size() > 2000) latencies_ms_.pop_front();
    }
    ++commands_in_window_;
    if (m.source != idx) {
      ++rejected_;
      return;  // source field must match the topic
    }
    pc::ArbiterCommand c{static_cast<pc::CommandSource>(m.source), m.command_id, m.linear_x,
                         m.angular_z, m.priority, m.ttl_s};
    const auto r = arbiter_.Submit(c, pc::SteadyNowS());
    if (r != pc::CommandArbiter::Result::kAccepted) ++rejected_;
  }

  void OnSafety(const SafetyStatus& s) {
    std::lock_guard<std::mutex> lk(mutex_);
    const bool was = estop_latched_;
    estop_latched_ = s.estop_latched;
    safety_ = s;
    if (!was && estop_latched_) {
      AbortGoalLocked("emergency stop");
      arbiter_.SetMode(pc::ControlMode::kIdle);
      limiter_.Reset();
      RCLCPP_WARN(get_logger(), "e-stop latched: output zeroed, mode -> IDLE");
    } else if (was && !estop_latched_) {
      // Reset: start clean in IDLE; an operator must select a mode explicitly.
      arbiter_.SetMode(pc::ControlMode::kIdle);
      follower_.Clear();
      limiter_.Reset();
      RCLCPP_INFO(get_logger(), "e-stop cleared: state reset, mode IDLE");
    }
  }

  void AbortGoalLocked(const std::string& reason) {
    if (goal_ && goal_->is_active()) {
      auto r = std::make_shared<FollowPath::Result>();
      r->success = false;
      r->reason = reason;
      goal_->abort(r);
    }
    goal_.reset();
    follower_.Clear();
  }

  void ControlStep(double dt) {
    std::unique_lock<std::mutex> lk(mutex_);
    ++iteration_;
    pc::Twist2D target;
    if (estop_latched_) {
      limiter_.Reset();
    } else if (goal_) {
      if (goal_->is_canceling()) {
        auto r = std::make_shared<FollowPath::Result>();
        r->success = false;
        r->reason = "canceled";
        goal_->canceled(r);
        goal_.reset();
        follower_.Clear();
      } else if (have_odom_) {
        const auto out = follower_.Compute(pose_, dt);
        target = out.command;
        if (out.status == pc::FollowerOutput::Status::kSucceeded) {
          auto r = std::make_shared<FollowPath::Result>();
          r->success = true;
          r->reason = "goal reached";
          goal_->succeed(r);
          goal_.reset();
          RCLCPP_INFO(get_logger(), "path complete");
        } else if (iteration_ % 5 == 0) {
          auto fb = std::make_shared<FollowPath::Feedback>();
          fb->current_index = static_cast<uint32_t>(out.current_index);
          fb->cross_track_error = static_cast<float>(out.cross_track_error);
          goal_->publish_feedback(fb);
        }
      }
    } else if (auto c = arbiter_.Output(pc::SteadyNowS())) {
      target = *c;
    }
    const pc::Twist2D out = estop_latched_ ? pc::Twist2D{} : limiter_.Limit(target, dt);
    last_output_ = out;

    geometry_msgs::msg::TwistStamped msg;
    msg.header.stamp = now();
    msg.header.frame_id = "base_link";
    msg.twist.linear.x = out.linear;
    msg.twist.angular.z = out.angular;

    RobotTelemetry tel;
    const bool send_tel = iteration_ % telemetry_every_ == 0;
    if (send_tel) {
      tel.header.stamp = msg.header.stamp;
      tel.header.frame_id = "odom";
      tel.robot_id = robot_id_;
      tel.sequence = ++telemetry_seq_;
      tel.pose.x = pose_.x;
      tel.pose.y = pose_.y;
      tel.pose.theta = pose_.theta;
      tel.linear_velocity = meas_linear_;
      tel.angular_velocity = meas_angular_;
      tel.control_mode = static_cast<uint8_t>(arbiter_.mode());
      tel.autonomy_state = autonomy_state_;
      tel.safety = safety_;
    }
    const bool send_metrics = iteration_ % metrics_every_ == 0;
    PerformanceMetrics pm;
    if (send_metrics) pm = BuildMetricsLocked(msg.header.stamp);
    lk.unlock();

    request_pub_->publish(msg);
    if (send_tel) telemetry_pub_->publish(tel);
    if (send_metrics) metrics_pub_->publish(pm);
  }

  PerformanceMetrics BuildMetricsLocked(const builtin_interfaces::msg::Time& stamp) {
    PerformanceMetrics pm;
    pm.header.stamp = stamp;
    pm.node_name = get_name();
    if (!latencies_ms_.empty()) {
      std::vector<double> v(latencies_ms_.begin(), latencies_ms_.end());
      double sum = 0;
      for (double x : v) sum += x;
      pm.command_latency_ms_mean = sum / v.size();
      std::sort(v.begin(), v.end());
      pm.command_latency_ms_p99 = v[std::min(v.size() - 1, static_cast<std::size_t>(std::ceil(0.99 * v.size())) - 1)];
    }
    const double now_s = pc::SteadyNowS();
    if (last_metrics_s_ > 0) pm.message_throughput_hz = commands_in_window_ / (now_s - last_metrics_s_);
    commands_in_window_ = 0;
    last_metrics_s_ = now_s;
    const auto ls = loop_->Stats();
    pm.control_loop_frequency_hz = ls.frequency_hz;
    pm.control_loop_jitter_ms = ls.mean_jitter_ms;
    pm.control_loop_jitter_p99_ms = ls.p99_jitter_ms;
    pm.control_loop_jitter_max_ms = ls.max_jitter_ms;
    pm.control_loop_overruns = ls.overruns;
    pm.control_loop_exec_time_ms = ls.mean_exec_ms;
    pm.window_samples = static_cast<uint32_t>(ls.samples);
    std::uint64_t missing = 0;
    for (const auto& s : cmd_stats_) missing += s.missing();
    pm.dropped_messages = missing;
    proc_.Sample();
    pm.cpu_percent = static_cast<float>(proc_.cpu_percent());
    pm.memory_mb = static_cast<float>(proc_.memory_mb());
    return pm;
  }

  std::mutex mutex_;
  std::string robot_id_;
  int telemetry_every_ = 5, metrics_every_ = 50;
  pc::VelocityLimiter limiter_;
  pc::WaypointFollower follower_;
  pc::CommandArbiter arbiter_;
  std::array<pc::CommandStats, 3> cmd_stats_;
  std::deque<double> latencies_ms_;
  std::uint64_t commands_in_window_ = 0, rejected_ = 0, iteration_ = 0, telemetry_seq_ = 0;
  double last_metrics_s_ = 0.0;
  pc::ProcessStats proc_;
  pc::Pose2D pose_;
  double meas_linear_ = 0.0, meas_angular_ = 0.0;
  bool have_odom_ = false;
  bool estop_latched_ = false;
  SafetyStatus safety_;
  std::string autonomy_state_ = "IDLE";
  pc::Twist2D last_output_;
  std::shared_ptr<GoalHandle> goal_;

  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr request_pub_;
  rclcpp::Publisher<RobotTelemetry>::SharedPtr telemetry_pub_;
  rclcpp::Publisher<PerformanceMetrics>::SharedPtr metrics_pub_;
  std::array<rclcpp::Subscription<RobotCommand>::SharedPtr, 3> cmd_subs_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<SafetyStatus>::SharedPtr safety_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr autonomy_state_sub_;
  rclcpp::Service<SetControlMode>::SharedPtr mode_srv_;
  rclcpp_action::Server<FollowPath>::SharedPtr action_server_;
  std::unique_ptr<pc::PeriodicLoop> loop_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<MotionController>();
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
