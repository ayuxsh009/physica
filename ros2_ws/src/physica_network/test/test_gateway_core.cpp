// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>

#include <cmath>
#include <map>

#include "physica_network/gateway_core.hpp"

using namespace physica_network;

namespace {
struct FakeBackend : GatewayBackend {
  std::vector<Move> moves;
  std::vector<std::string> estops;
  std::vector<int> modes;
  bool services_ok = true;
  void PublishMove(std::uint32_t, const Move& m) override { moves.push_back(m); }
  void RequestEstop(const std::string& r, Reply reply) override {
    estops.push_back(r);
    reply(services_ok, services_ok ? "ok" : "down");
  }
  void RequestMode(std::uint8_t m, Reply reply) override {
    modes.push_back(m);
    reply(services_ok, "x");
  }
  Status GetStatus() override { return Status{3, 0, 0, 1.0, 2.0, 0.5, 0.1, 0.0}; }
};

struct Harness {
  FakeBackend be;
  std::map<int, std::vector<Frame>> out;
  std::vector<int> closed;
  std::vector<std::pair<std::uint16_t, Telemetry>> udp;
  GatewayCore core;
  std::uint32_t seq = 0;

  Harness()
      : core(GatewayConfig{}, &be,
             [this](int c, std::vector<std::uint8_t> b) {
               auto f = DecodeDatagram(b.data(), b.size());
               ASSERT_TRUE(f);
               out[c].push_back(*f);
             },
             [this](int c) { closed.push_back(c); },
             [this](const std::string&, std::uint16_t port, std::vector<std::uint8_t> b) {
               auto f = DecodeDatagram(b.data(), b.size());
               udp.emplace_back(port, *DecodeTelemetry(f->payload));
             },
             [] { return 42ull; }) {}

  void Send(int c, MsgType t, std::vector<std::uint8_t> payload = {}, double now = 0.0, std::uint16_t flags = 0) {
    Frame f;
    f.type = t;
    f.seq = ++seq;
    f.flags = flags;
    f.payload = std::move(payload);
    auto b = EncodeFrame(f);
    core.OnData(c, b.data(), b.size(), now);
  }
  Frame Last(int c) { return out[c].back(); }
  void Hello(int c, std::uint16_t udp_port = 0, double now = 0.0) {
    Send(c, MsgType::kHello, Encode(physica_network::Hello{1, udp_port, "t"}), now);
  }
};
}  // namespace

TEST(GatewayCore, HelloAssignsSession) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  h.Hello(1);
  auto f = h.Last(1);
  ASSERT_EQ(f.type, MsgType::kHelloAck);
  auto ack = DecodeHelloAck(f.payload);
  EXPECT_EQ(ack->session_id, 1u);
  EXPECT_EQ(ack->timeout_ms, 2000);
}

TEST(GatewayCore, MoveRequiresSession) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  h.Send(1, MsgType::kMove, Encode(Move{0.2, 0, 0.5f, 0}));
  EXPECT_EQ(h.Last(1).type, MsgType::kNack);
  EXPECT_EQ(DecodeNack(h.Last(1).payload)->code, NackCode::kNoSession);
  EXPECT_TRUE(h.be.moves.empty());
}

TEST(GatewayCore, MovePublishedAndAckedOnRequest) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  h.Hello(1);
  const auto before = h.out[1].size();
  h.Send(1, MsgType::kMove, Encode(Move{0.2, 0.1, 0.5f, 3}));
  EXPECT_EQ(h.out[1].size(), before);  // no ACK unless requested
  h.Send(1, MsgType::kMove, Encode(Move{0.3, 0.1, 0.5f, 3}), 0.0, kFlagAckRequested);
  ASSERT_EQ(h.be.moves.size(), 2u);
  EXPECT_DOUBLE_EQ(h.be.moves[1].linear, 0.3);
  EXPECT_EQ(h.Last(1).type, MsgType::kAck);
  EXPECT_EQ(DecodeAck(h.Last(1).payload)->seq, h.seq);
}

TEST(GatewayCore, InvalidMoveRejected) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  h.Hello(1);
  h.Send(1, MsgType::kMove, Encode(Move{NAN, 0, 0.5f, 0}));
  h.Send(1, MsgType::kMove, Encode(Move{9.0, 0, 0.5f, 0}));
  h.Send(1, MsgType::kMove, Encode(Move{0.1, 0, 0.0f, 0}));  // ttl 0
  h.Send(1, MsgType::kMove, {1, 2, 3});
  EXPECT_TRUE(h.be.moves.empty());
  EXPECT_EQ(h.core.counters().rejected_moves, 4u);
}

TEST(GatewayCore, RateLimit) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  h.Hello(1);
  for (int i = 0; i < 150; ++i) h.Send(1, MsgType::kMove, Encode(Move{0.1, 0, 0.5f, 0}), 0.0);
  EXPECT_EQ(h.be.moves.size(), 100u);  // bucket of 100 at t=0
  h.Send(1, MsgType::kMove, Encode(Move{0.1, 0, 0.5f, 0}), 0.05);  // +5 tokens
  EXPECT_EQ(h.be.moves.size(), 101u);
}

TEST(GatewayCore, HeartbeatTimeoutStopsRobotAndCloses) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  h.Hello(1);
  h.Send(1, MsgType::kMove, Encode(Move{0.3, 0, 1.0f, 0}), 0.1);
  h.Send(1, MsgType::kHeartbeat, {}, 1.5);
  h.core.Tick(3.0);  // 1.5 s since last frame < 2 s
  EXPECT_TRUE(h.closed.empty());
  h.core.Tick(3.6);
  ASSERT_EQ(h.closed, std::vector<int>{1});
  ASSERT_EQ(h.be.moves.size(), 2u);
  EXPECT_DOUBLE_EQ(h.be.moves.back().linear, 0.0);  // stop issued
  EXPECT_EQ(h.core.session_count(), 0u);
}

TEST(GatewayCore, DisconnectOfNonMoverDoesNotStopOthers) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  h.core.OnConnect(2, "127.0.0.1", 0.0);
  h.Hello(1);
  h.Hello(2);
  h.Send(1, MsgType::kMove, Encode(Move{0.3, 0, 1.0f, 0}));
  h.core.OnDisconnect(2);
  EXPECT_EQ(h.be.moves.size(), 1u);
  h.core.OnDisconnect(1);
  EXPECT_EQ(h.be.moves.size(), 2u);
  EXPECT_DOUBLE_EQ(h.be.moves.back().linear, 0.0);
}

TEST(GatewayCore, EstopWorksWithoutHelloAndIsAcked) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  const std::string reason = "button";
  h.Send(1, MsgType::kEstop, std::vector<std::uint8_t>(reason.begin(), reason.end()));
  ASSERT_EQ(h.be.estops.size(), 1u);
  EXPECT_EQ(h.be.estops[0], "external: button");
  EXPECT_EQ(h.Last(1).type, MsgType::kAck);
  h.be.services_ok = false;
  h.Send(1, MsgType::kEstop);
  EXPECT_EQ(h.Last(1).type, MsgType::kNack);
}

TEST(GatewayCore, EchoReturnsSameSeqAndPayload) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  h.Send(1, MsgType::kEcho, {1, 2, 3, 4});
  auto f = h.Last(1);
  EXPECT_EQ(f.type, MsgType::kEcho);
  EXPECT_EQ(f.seq, h.seq);
  EXPECT_EQ(f.payload, (std::vector<std::uint8_t>{1, 2, 3, 4}));
  EXPECT_EQ(f.timestamp_ns, 42u);
}

TEST(GatewayCore, StatusAndSetMode) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  h.Hello(1);
  h.Send(1, MsgType::kStatusReq);
  auto st = DecodeStatus(h.Last(1).payload);
  ASSERT_TRUE(st);
  EXPECT_EQ(st->control_mode, 3);
  h.Send(1, MsgType::kSetMode, {3});
  EXPECT_EQ(h.be.modes, std::vector<int>{3});
  EXPECT_EQ(h.Last(1).type, MsgType::kAck);
  h.Send(1, MsgType::kSetMode, {7});
  EXPECT_EQ(h.Last(1).type, MsgType::kNack);
}

TEST(GatewayCore, CorruptFrameNacked) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  Frame f;
  f.type = MsgType::kHeartbeat;
  auto b = EncodeFrame(f);
  b.back() ^= 1;
  h.core.OnData(1, b.data(), b.size(), 0.0);
  ASSERT_FALSE(h.out[1].empty());
  EXPECT_EQ(DecodeNack(h.Last(1).payload)->code, NackCode::kBadFrame);
}

TEST(GatewayCore, TelemetryOnlyToSessionsWithUdpPort) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  h.core.OnConnect(2, "127.0.0.1", 0.0);
  h.Hello(1, 7401);
  h.Hello(2, 0);
  Telemetry t;
  t.sequence = 9;
  t.x = 1.25;
  h.core.BroadcastTelemetry(t);
  ASSERT_EQ(h.udp.size(), 1u);
  EXPECT_EQ(h.udp[0].first, 7401);
  EXPECT_EQ(h.udp[0].second.session_id, 1u);
  EXPECT_DOUBLE_EQ(h.udp[0].second.x, 1.25);
}

TEST(GatewayCore, ByeStopsAndCloses) {
  Harness h;
  h.core.OnConnect(1, "127.0.0.1", 0.0);
  h.Hello(1);
  h.Send(1, MsgType::kMove, Encode(Move{0.3, 0, 1.0f, 0}));
  h.Send(1, MsgType::kBye);
  EXPECT_EQ(h.closed, std::vector<int>{1});
  EXPECT_DOUBLE_EQ(h.be.moves.back().linear, 0.0);
}
