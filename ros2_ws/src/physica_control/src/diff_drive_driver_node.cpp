// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
//
// diff_drive_driver: converts the *safety-gated* body velocity into wheel velocities for the
// ros2_control JointGroupVelocityController and integrates wheel odometry.
//
//   /physica/cmd_vel/safe  --> inverse kinematics --> /wheel_velocity_controller/commands
//   /joint_states          --> OdometryIntegrator --> /odom + TF odom->base_link
//
// The odom frame is initialised at the known spawn pose, so it coincides with the world /
// map frame until odometry drift accumulates (PLAN.md decision A7).
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "physica_control/diff_drive_kinematics.hpp"
#include "physica_control/odometry_integrator.hpp"
#include "physica_control/time_utils.hpp"

namespace pc = physica_control;
using namespace std::chrono_literals;

class DiffDriveDriver : public rclcpp::Node {
 public:
  DiffDriveDriver()
      : Node("diff_drive_driver"),
        kin_(declare_parameter("wheel_separation", 0.34), declare_parameter("wheel_radius", 0.06),
             declare_parameter("max_wheel_speed", 12.0)),
        odom_(kin_) {
    left_joint_ = declare_parameter("left_wheel_joint", "left_wheel_joint");
    right_joint_ = declare_parameter("right_wheel_joint", "right_wheel_joint");
    cmd_timeout_s_ = declare_parameter("command_timeout_s", 0.3);
    odom_frame_ = declare_parameter("odom_frame", "odom");
    base_frame_ = declare_parameter("base_frame", "base_link");
    publish_tf_ = declare_parameter("publish_tf", true);
    initial_.x = declare_parameter("initial_x", 0.0);
    initial_.y = declare_parameter("initial_y", 0.0);
    initial_.theta = declare_parameter("initial_yaw", 0.0);
    odom_.Reset(initial_);
    const double rate = declare_parameter("rate_hz", 50.0);
    gyro_weight_ = declare_parameter("gyro_weight", 0.98);  // 0 = wheel-only odometry
    imu_timeout_s_ = declare_parameter("imu_timeout_s", 0.2);

    wheel_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(
        "/wheel_velocity_controller/commands", rclcpp::QoS(10).reliable());
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", rclcpp::QoS(10).reliable());
    tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    safe_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "/physica/cmd_vel/safe", rclcpp::QoS(rclcpp::KeepLast(1)).reliable(),
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr m) {
          {
            std::lock_guard<std::mutex> lk(mutex_);
            cmd_linear_ = m->twist.linear.x;
            cmd_angular_ = m->twist.angular.z;
            last_cmd_s_ = pc::SteadyNowS();
          }
          // Event-driven: actuate as soon as a safe command arrives (no extra timer delay).
          Tick(true);
        });
    joint_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", rclcpp::QoS(10), [this](sensor_msgs::msg::JointState::ConstSharedPtr m) { OnJoints(*m); });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        "/imu", rclcpp::SensorDataQoS(), [this](sensor_msgs::msg::Imu::ConstSharedPtr m) {
          std::lock_guard<std::mutex> lk(mutex_);
          gyro_z_ = m->angular_velocity.z;
          last_imu_s_ = pc::SteadyNowS();
        });
    period_s_ = 1.0 / rate;
    // Timer = watchdog + keep-alive: it publishes only if no command-driven output went out
    // during the last period (and publishes zeros once commands go stale).
    timer_ = create_wall_timer(std::chrono::duration<double>(period_s_), [this] { Tick(false); });
    pubcheck_timer_ = create_wall_timer(5s, [this] {
      // R11: ROS topics have no access control; warn if anything else publishes safe commands.
      const auto n = count_publishers("/physica/cmd_vel/safe");
      if (n > 1) RCLCPP_WARN(get_logger(), "%zu publishers on /physica/cmd_vel/safe (expected 1)", n);
    });
    RCLCPP_INFO(get_logger(), "diff_drive_driver ready (L=%.3f m, r=%.3f m)", kin_.wheel_separation(),
                kin_.wheel_radius());
  }

 private:
  void Tick(bool event) {
    double v = 0, w = 0;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      const double now_s = pc::SteadyNowS();
      if (!event && now_s - last_pub_s_ < 0.75 * period_s_) return;
      last_pub_s_ = now_s;
      const bool fresh = (pc::SteadyNowS() - last_cmd_s_) <= cmd_timeout_s_;
      if (fresh) {
        v = cmd_linear_;
        w = cmd_angular_;
      } else if (was_fresh_) {
        RCLCPP_WARN(get_logger(), "no safe command for %.2f s: stopping wheels", cmd_timeout_s_);
      }
      was_fresh_ = fresh;
    }
    const auto ws = kin_.ToWheelSpeeds(v, w);
    std_msgs::msg::Float64MultiArray msg;
    msg.data = {ws.left, ws.right};
    wheel_pub_->publish(msg);
  }

  void OnJoints(const sensor_msgs::msg::JointState& m) {
    int li = -1, ri = -1;
    for (std::size_t i = 0; i < m.name.size(); ++i) {
      if (m.name[i] == left_joint_) li = static_cast<int>(i);
      if (m.name[i] == right_joint_) ri = static_cast<int>(i);
    }
    if (li < 0 || ri < 0 || m.position.size() < m.name.size()) return;
    const rclcpp::Time stamp(m.header.stamp, get_clock()->get_clock_type());
    const double dt = have_stamp_ ? (stamp - last_stamp_).seconds() : 0.0;
    if (have_stamp_ && dt <= 0.0) return;  // duplicate or out-of-order sample
    double gyro = 0.0, weight = 0.0;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      if (gyro_weight_ > 0.0 && pc::SteadyNowS() - last_imu_s_ <= imu_timeout_s_) {
        gyro = gyro_z_;
        weight = gyro_weight_;
      }
    }
    odom_.UpdateWithGyro(m.position[li], m.position[ri], dt, gyro, weight);
    last_stamp_ = stamp;
    have_stamp_ = true;

    const auto& p = odom_.pose();
    nav_msgs::msg::Odometry o;
    o.header.stamp = m.header.stamp;
    o.header.frame_id = odom_frame_;
    o.child_frame_id = base_frame_;
    o.pose.pose.position.x = p.x;
    o.pose.pose.position.y = p.y;
    o.pose.pose.orientation.z = std::sin(p.theta / 2);
    o.pose.pose.orientation.w = std::cos(p.theta / 2);
    o.twist.twist.linear.x = odom_.linear_velocity();
    o.twist.twist.angular.z = odom_.angular_velocity();
    // Rough constant covariance: wheel odometry only, uncertainty grows unbounded (not modelled).
    o.pose.covariance[0] = o.pose.covariance[7] = 0.01;
    o.pose.covariance[35] = 0.02;
    odom_pub_->publish(o);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped t;
      t.header = o.header;
      t.child_frame_id = base_frame_;
      t.transform.translation.x = p.x;
      t.transform.translation.y = p.y;
      t.transform.rotation = o.pose.pose.orientation;
      tf_->sendTransform(t);
    }
  }

  pc::DiffDriveKinematics kin_;
  pc::OdometryIntegrator odom_;
  pc::Pose2D initial_;
  std::string left_joint_, right_joint_, odom_frame_, base_frame_;
  double cmd_timeout_s_ = 0.3;
  bool publish_tf_ = true;

  std::mutex mutex_;
  double cmd_linear_ = 0, cmd_angular_ = 0, last_cmd_s_ = -1e9;
  bool was_fresh_ = false;
  double period_s_ = 0.02, last_pub_s_ = -1e9;
  double gyro_z_ = 0.0, last_imu_s_ = -1e9, gyro_weight_ = 0.98, imu_timeout_s_ = 0.2;
  rclcpp::Time last_stamp_;
  bool have_stamp_ = false;

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr safe_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr timer_, pubcheck_timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DiffDriveDriver>());
  rclcpp::shutdown();
  return 0;
}
