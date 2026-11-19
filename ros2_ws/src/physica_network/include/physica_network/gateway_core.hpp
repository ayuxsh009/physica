// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
//
// Protocol/session logic of the network gateway, independent of ROS and sockets:
// the node wires it to a TcpServer (bytes in/out) and to ROS (GatewayBackend).
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "physica_network/frame_codec.hpp"
#include "physica_network/protocol.hpp"

namespace physica_network {

class GatewayBackend {
 public:
  using Reply = std::function<void(bool ok, const std::string& message)>;
  virtual ~GatewayBackend() = default;
  // Publish an external velocity command (zero = stop).
  virtual void PublishMove(std::uint32_t session_id, const Move& m) = 0;
  virtual void RequestEstop(const std::string& reason, Reply reply) = 0;
  virtual void RequestMode(std::uint8_t mode, Reply reply) = 0;
  virtual Status GetStatus() = 0;
};

struct GatewayConfig {
  std::uint16_t heartbeat_ms = 500;
  std::uint16_t timeout_ms = 2000;  // no frame for this long -> stop + disconnect
  double max_linear = 2.0;          // protocol sanity bounds; safety_controller enforces real limits
  double max_angular = 4.0;
  double max_ttl_s = 2.0;
  double max_move_rate_hz = 100.0;  // token bucket per session
};

// MOVE flags bit 0: client requests an ACK for this MOVE.
constexpr std::uint16_t kFlagAckRequested = 0x0001;

class GatewayCore {
 public:
  using SendFn = std::function<void(int client, std::vector<std::uint8_t> bytes)>;
  using CloseFn = std::function<void(int client)>;
  using UdpFn = std::function<void(const std::string& ip, std::uint16_t port, std::vector<std::uint8_t> bytes)>;

  struct Counters {
    std::uint64_t frames_in = 0, moves = 0, nacks = 0, timeouts = 0, rejected_moves = 0, telemetry_out = 0;
  };

  GatewayCore(GatewayConfig cfg, GatewayBackend* backend, SendFn send, CloseFn close, UdpFn udp,
              std::function<std::uint64_t()> clock_ns);

  void OnConnect(int client, const std::string& peer_ip, double now_s);
  void OnData(int client, const std::uint8_t* data, std::size_t len, double now_s);
  void OnDisconnect(int client);
  // Detect heartbeat timeouts. Call periodically (e.g. 20 Hz).
  void Tick(double now_s);
  void BroadcastTelemetry(Telemetry t);

  std::size_t session_count() const;
  Counters counters() const;

 private:
  struct Session {
    std::string peer_ip;
    std::uint32_t session_id = 0;  // 0 until HELLO
    std::string name;
    std::uint16_t udp_port = 0;
    double last_rx_s = 0.0;
    std::uint32_t tx_seq = 0;
    StreamDecoder decoder;
    double tokens = 0.0;
    double tokens_s = 0.0;
  };
  void Handle(int client, Session& s, const Frame& f, double now_s);
  void SendFrame(int client, Session& s, MsgType type, std::vector<std::uint8_t> payload);
  void SendNack(int client, Session& s, const Frame& f, NackCode code, const std::string& msg);
  void SendAck(int client, Session& s, const Frame& f);
  void StopIfMover(std::uint32_t session_id);

  GatewayConfig cfg_;
  GatewayBackend* backend_;
  SendFn send_;
  CloseFn close_;
  UdpFn udp_;
  std::function<std::uint64_t()> clock_ns_;
  mutable std::recursive_mutex mutex_;
  std::map<int, Session> sessions_;
  std::uint32_t next_session_ = 1;
  std::uint32_t last_mover_ = 0;  // session whose MOVE is currently in effect
  Counters counters_;
};

}  // namespace physica_network
