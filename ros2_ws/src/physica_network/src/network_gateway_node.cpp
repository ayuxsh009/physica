// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
//
// network_gateway: exposes the robot to non-ROS clients over the Physica binary protocol.
//   TCP 127.0.0.1:7400  commands / status / heartbeats / e-stop   (GatewayCore + TcpServer)
//   UDP -> client:port  telemetry stream (10 Hz, from /physica/telemetry)
// External MOVE commands are published as RobotCommand(source=EXTERNAL) and therefore go
// through motion_controller arbitration and safety_controller like every other source.
#include <time.h>

#include <memory>
#include <mutex>
#include <string>

#include <physica_interfaces/msg/robot_command.hpp>
#include <physica_interfaces/msg/robot_telemetry.hpp>
#include <physica_interfaces/srv/emergency_stop.hpp>
#include <physica_interfaces/srv/set_control_mode.hpp>
#include <rclcpp/rclcpp.hpp>

#include "physica_network/gateway_core.hpp"
#include "physica_network/tcp_server.hpp"

namespace pn = physica_network;
using physica_interfaces::msg::RobotCommand;
using physica_interfaces::msg::RobotTelemetry;
using physica_interfaces::srv::EmergencyStop;
using physica_interfaces::srv::SetControlMode;

namespace {
std::uint64_t MonoNs() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL + static_cast<std::uint64_t>(ts.tv_nsec);
}
double MonoS() { return MonoNs() / 1e9; }
}  // namespace

class NetworkGateway : public rclcpp::Node, public pn::GatewayBackend {
 public:
  NetworkGateway() : Node("network_gateway") {
    pn::TcpServer::Config tc;
    tc.bind_address = declare_parameter("bind_address", "127.0.0.1");
    tc.port = static_cast<std::uint16_t>(declare_parameter("tcp_port", 7400));
    tc.max_clients = static_cast<std::size_t>(declare_parameter("max_clients", 8));
    const bool allow_remote = declare_parameter("allow_remote", false);
    pn::GatewayConfig gc;
    gc.heartbeat_ms = static_cast<std::uint16_t>(declare_parameter("heartbeat_ms", 500));
    gc.timeout_ms = static_cast<std::uint16_t>(declare_parameter("session_timeout_ms", 2000));
    gc.max_move_rate_hz = declare_parameter("max_move_rate_hz", 100.0);

    if (tc.bind_address != "127.0.0.1" && tc.bind_address != "localhost") {
      if (!allow_remote) {
        RCLCPP_FATAL(get_logger(), "refusing to bind %s: the protocol has no authentication or "
                     "encryption. Set allow_remote:=true to override.", tc.bind_address.c_str());
        throw std::runtime_error("remote bind not allowed");
      }
      RCLCPP_WARN(get_logger(), "SECURITY: binding %s with NO authentication/encryption; any host "
                  "that can reach this port can drive the robot.", tc.bind_address.c_str());
    }
    if (tc.bind_address == "localhost") tc.bind_address = "127.0.0.1";

    cmd_pub_ = create_publisher<RobotCommand>(
        "/physica/cmd/external",
        rclcpp::QoS(rclcpp::KeepLast(10)).reliable().deadline(std::chrono::milliseconds(200)));
    estop_cli_ = create_client<EmergencyStop>("/physica/emergency_stop");
    mode_cli_ = create_client<SetControlMode>("/physica/set_control_mode");
    tel_sub_ = create_subscription<RobotTelemetry>(
        "/physica/telemetry", rclcpp::QoS(rclcpp::KeepLast(10)).best_effort(),
        [this](RobotTelemetry::ConstSharedPtr m) { OnTelemetry(*m); });

    core_ = std::make_unique<pn::GatewayCore>(
        gc, this,
        [this](int c, std::vector<std::uint8_t> b) { server_->Send(c, std::move(b)); },
        [this](int c) { server_->Close(c); },
        [this](const std::string& ip, std::uint16_t port, std::vector<std::uint8_t> b) { udp_.SendTo(ip, port, b); },
        MonoNs);
    server_ = std::make_unique<pn::TcpServer>(
        tc,
        [this](int c, const std::string& ip) {
          core_->OnConnect(c, ip, MonoS());
          RCLCPP_INFO(get_logger(), "client %d connected from %s", c, ip.c_str());
        },
        [this](int c, const std::uint8_t* d, std::size_t n) { core_->OnData(c, d, n, MonoS()); },
        [this](int c) {
          core_->OnDisconnect(c);
          RCLCPP_INFO(get_logger(), "client %d disconnected", c);
        });
    if (!server_->Start()) {
      RCLCPP_FATAL(get_logger(), "TCP server failed: %s", server_->error().c_str());
      throw std::runtime_error(server_->error());
    }
    tick_ = create_wall_timer(std::chrono::milliseconds(50), [this] {
      const auto before = core_->counters().timeouts;
      core_->Tick(MonoS());
      if (core_->counters().timeouts != before)
        RCLCPP_WARN(get_logger(), "client heartbeat timeout: robot stopped, session closed");
    });
    RCLCPP_INFO(get_logger(), "network_gateway listening on tcp://%s:%u", tc.bind_address.c_str(), server_->port());
  }

  ~NetworkGateway() override {
    if (server_) server_->Stop();
  }

  // ---- GatewayBackend
  void PublishMove(std::uint32_t /*session*/, const pn::Move& m) override {
    RobotCommand c;
    c.header.stamp = now();
    c.header.frame_id = "base_link";
    c.command_id = ++cmd_id_;
    c.sent_monotonic_ns = MonoNs();
    c.source = RobotCommand::SOURCE_EXTERNAL;
    c.linear_x = m.linear;
    c.angular_z = m.angular;
    c.priority = m.priority;
    c.ttl_s = m.ttl_s;
    cmd_pub_->publish(c);
  }

  void RequestEstop(const std::string& reason, Reply reply) override {
    if (!estop_cli_->service_is_ready()) return reply(false, "emergency_stop service unavailable");
    auto req = std::make_shared<EmergencyStop::Request>();
    req->reason = reason;
    estop_cli_->async_send_request(req, [reply](rclcpp::Client<EmergencyStop>::SharedFuture f) {
      auto r = f.get();
      reply(r->success, r->message);
    });
  }

  void RequestMode(std::uint8_t mode, Reply reply) override {
    if (!mode_cli_->service_is_ready()) return reply(false, "set_control_mode service unavailable");
    auto req = std::make_shared<SetControlMode::Request>();
    req->mode = mode;
    mode_cli_->async_send_request(req, [reply](rclcpp::Client<SetControlMode>::SharedFuture f) {
      auto r = f.get();
      reply(r->success, r->message);
    });
  }

  pn::Status GetStatus() override {
    std::lock_guard<std::mutex> lk(tel_mutex_);
    return status_;
  }

 private:
  void OnTelemetry(const RobotTelemetry& m) {
    pn::Telemetry t;
    t.sequence = m.sequence;
    t.x = m.pose.x;
    t.y = m.pose.y;
    t.theta = m.pose.theta;
    t.linear = m.linear_velocity;
    t.angular = m.angular_velocity;
    t.control_mode = m.control_mode;
    t.safety_level = m.safety.level;
    t.estop_latched = m.safety.estop_latched;
    t.min_obstacle = m.safety.min_obstacle_distance;
    {
      std::lock_guard<std::mutex> lk(tel_mutex_);
      status_ = pn::Status{t.control_mode, t.safety_level, t.estop_latched, t.x, t.y, t.theta, t.linear, t.angular};
    }
    core_->BroadcastTelemetry(t);
  }

  std::unique_ptr<pn::GatewayCore> core_;
  std::unique_ptr<pn::TcpServer> server_;
  pn::UdpSender udp_;
  std::mutex tel_mutex_;
  pn::Status status_;
  std::uint64_t cmd_id_ = 0;
  rclcpp::Publisher<RobotCommand>::SharedPtr cmd_pub_;
  rclcpp::Client<EmergencyStop>::SharedPtr estop_cli_;
  rclcpp::Client<SetControlMode>::SharedPtr mode_cli_;
  rclcpp::Subscription<RobotTelemetry>::SharedPtr tel_sub_;
  rclcpp::TimerBase::SharedPtr tick_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    // Service responses arrive on the executor while the network thread keeps running.
    rclcpp::spin(std::make_shared<NetworkGateway>());
  } catch (const std::exception& e) {
    fprintf(stderr, "network_gateway: %s\n", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
