// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_network/gateway_core.hpp"

#include <algorithm>
#include <cmath>

namespace physica_network {

GatewayCore::GatewayCore(GatewayConfig cfg, GatewayBackend* backend, SendFn send, CloseFn close, UdpFn udp,
                         std::function<std::uint64_t()> clock_ns)
    : cfg_(cfg),
      backend_(backend),
      send_(std::move(send)),
      close_(std::move(close)),
      udp_(std::move(udp)),
      clock_ns_(std::move(clock_ns)) {}

void GatewayCore::OnConnect(int client, const std::string& peer_ip, double now_s) {
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  Session s;
  s.peer_ip = peer_ip;
  s.last_rx_s = now_s;
  s.tokens = cfg_.max_move_rate_hz;
  s.tokens_s = now_s;
  sessions_[client] = std::move(s);
}

void GatewayCore::OnDisconnect(int client) {
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  auto it = sessions_.find(client);
  if (it == sessions_.end()) return;
  StopIfMover(it->second.session_id);
  sessions_.erase(it);
}

void GatewayCore::StopIfMover(std::uint32_t session_id) {
  // Only stop the robot if this session's command is the one in effect; another client's
  // command must not be overridden by an unrelated disconnect.
  if (session_id != 0 && session_id == last_mover_) {
    backend_->PublishMove(session_id, Move{0.0, 0.0, 0.5f, 255});
    last_mover_ = 0;
  }
}

void GatewayCore::OnData(int client, const std::uint8_t* data, std::size_t len, double now_s) {
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  auto it = sessions_.find(client);
  if (it == sessions_.end()) return;
  Session& s = it->second;
  s.decoder.Feed(data, len);
  while (true) {
    auto f = s.decoder.Next();
    if (s.decoder.last_dropped()) {
      ++counters_.nacks;
      Frame dummy;
      SendNack(client, s, dummy, NackCode::kBadFrame, "corrupt frame dropped (crc/header)");
    }
    if (!f) break;
    ++counters_.frames_in;
    s.last_rx_s = now_s;
    Handle(client, s, *f, now_s);
    if (sessions_.find(client) == sessions_.end()) return;  // closed by BYE
  }
}

void GatewayCore::SendFrame(int client, Session& s, MsgType type, std::vector<std::uint8_t> payload) {
  Frame f;
  f.type = type;
  f.seq = ++s.tx_seq;
  f.timestamp_ns = clock_ns_();
  f.payload = std::move(payload);
  send_(client, EncodeFrame(f));
}

void GatewayCore::SendAck(int client, Session& s, const Frame& f) {
  SendFrame(client, s, MsgType::kAck, Encode(Ack{f.seq, f.type}));
}

void GatewayCore::SendNack(int client, Session& s, const Frame& f, NackCode code, const std::string& msg) {
  ++counters_.nacks;
  SendFrame(client, s, MsgType::kNack, Encode(Nack{f.seq, f.type, code, msg}));
}

void GatewayCore::Handle(int client, Session& s, const Frame& f, double now_s) {
  // ESTOP and ECHO work without a session: stopping the robot must never require a handshake.
  switch (f.type) {
    case MsgType::kEcho: {
      Frame r = f;  // same seq + payload, server timestamp
      r.timestamp_ns = clock_ns_();
      send_(client, EncodeFrame(r));
      return;
    }
    case MsgType::kEstop: {
      std::string reason(f.payload.begin(), f.payload.end());
      if (reason.empty()) reason = "network client";
      const std::uint32_t seq = f.seq;
      backend_->RequestEstop("external: " + reason, [this, client, seq](bool ok, const std::string& m) {
        std::lock_guard<std::recursive_mutex> lk(mutex_);
        auto it = sessions_.find(client);
        if (it == sessions_.end()) return;
        Frame q;
        q.seq = seq;
        q.type = MsgType::kEstop;
        if (ok) SendAck(client, it->second, q);
        else SendNack(client, it->second, q, NackCode::kUnavailable, m);
      });
      return;
    }
    case MsgType::kHello: {
      auto h = DecodeHello(f.payload);
      if (!h) return SendNack(client, s, f, NackCode::kInvalidValue, "bad HELLO payload");
      if (s.session_id == 0) s.session_id = next_session_++;
      s.name = h->client_name;
      s.udp_port = h->udp_port;
      SendFrame(client, s, MsgType::kHelloAck, Encode(HelloAck{s.session_id, cfg_.heartbeat_ms, cfg_.timeout_ms}));
      return;
    }
    default:
      break;
  }
  if (s.session_id == 0) return SendNack(client, s, f, NackCode::kNoSession, "send HELLO first");

  switch (f.type) {
    case MsgType::kHeartbeat:
      return;
    case MsgType::kMove: {
      auto m = DecodeMove(f.payload);
      if (!m || !std::isfinite(m->linear) || !std::isfinite(m->angular) || !std::isfinite(m->ttl_s) ||
          std::abs(m->linear) > cfg_.max_linear || std::abs(m->angular) > cfg_.max_angular ||
          m->ttl_s <= 0.0f || m->ttl_s > cfg_.max_ttl_s) {
        ++counters_.rejected_moves;
        return SendNack(client, s, f, NackCode::kInvalidValue, "MOVE out of range or malformed");
      }
      s.tokens = std::min(cfg_.max_move_rate_hz, s.tokens + (now_s - s.tokens_s) * cfg_.max_move_rate_hz);
      s.tokens_s = now_s;
      if (s.tokens < 1.0) {
        ++counters_.rejected_moves;
        return SendNack(client, s, f, NackCode::kRateLimited, "MOVE rate limit exceeded");
      }
      s.tokens -= 1.0;
      ++counters_.moves;
      last_mover_ = s.session_id;
      backend_->PublishMove(s.session_id, *m);
      if (f.flags & kFlagAckRequested) SendAck(client, s, f);
      return;
    }
    case MsgType::kStatusReq:
      return SendFrame(client, s, MsgType::kStatus, Encode(backend_->GetStatus()));
    case MsgType::kSetMode: {
      if (f.payload.size() != 1 || f.payload[0] > 3)
        return SendNack(client, s, f, NackCode::kInvalidValue, "mode must be 0..3");
      const std::uint32_t seq = f.seq;
      backend_->RequestMode(f.payload[0], [this, client, seq](bool ok, const std::string& m) {
        std::lock_guard<std::recursive_mutex> lk(mutex_);
        auto it = sessions_.find(client);
        if (it == sessions_.end()) return;
        Frame q;
        q.seq = seq;
        q.type = MsgType::kSetMode;
        if (ok) SendAck(client, it->second, q);
        else SendNack(client, it->second, q, NackCode::kRejected, m);
      });
      return;
    }
    case MsgType::kBye:
      StopIfMover(s.session_id);
      sessions_.erase(client);
      close_(client);
      return;
    default:
      return SendNack(client, s, f, NackCode::kUnknownType, "unexpected message type from client");
  }
}

void GatewayCore::Tick(double now_s) {
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  std::vector<int> expired;
  for (auto& [client, s] : sessions_) {
    if (now_s - s.last_rx_s > cfg_.timeout_ms / 1000.0) expired.push_back(client);
  }
  for (int client : expired) {
    ++counters_.timeouts;
    StopIfMover(sessions_[client].session_id);
    sessions_.erase(client);
    close_(client);
  }
}

void GatewayCore::BroadcastTelemetry(Telemetry t) {
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  for (auto& [client, s] : sessions_) {
    if (s.session_id == 0 || s.udp_port == 0) continue;
    t.session_id = s.session_id;
    Frame f;
    f.type = MsgType::kTelemetry;
    f.seq = static_cast<std::uint32_t>(t.sequence);
    f.timestamp_ns = clock_ns_();
    f.payload = Encode(t);
    udp_(s.peer_ip, s.udp_port, EncodeFrame(f));
    ++counters_.telemetry_out;
  }
}

std::size_t GatewayCore::session_count() const {
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  return sessions_.size();
}

GatewayCore::Counters GatewayCore::counters() const {
  std::lock_guard<std::recursive_mutex> lk(mutex_);
  return counters_;
}

}  // namespace physica_network
