// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include <gtest/gtest.h>

#include <atomic>
#include <cmath>
#include <cstring>
#include <random>
#include <thread>

#include "physica_network/crc32.hpp"
#include "physica_network/frame_codec.hpp"
#include "physica_network/thread_safe_queue.hpp"

using namespace physica_network;

TEST(Crc32, StandardCheckValue) {
  const char* s = "123456789";
  EXPECT_EQ(Crc32(s, 9), 0xCBF43926u);  // CRC-32/ISO-HDLC check value
  EXPECT_EQ(Crc32("", 0), 0u);
}

TEST(Crc32, Incremental) {
  const char* s = "123456789";
  EXPECT_EQ(Crc32(s + 4, 5, Crc32(s, 4)), 0xCBF43926u);
}

Frame MakeFrame(MsgType t, std::uint32_t seq, std::vector<std::uint8_t> payload = {}) {
  Frame f;
  f.type = t;
  f.seq = seq;
  f.timestamp_ns = 123456789012345ull;
  f.payload = std::move(payload);
  return f;
}

TEST(Codec, HeaderLayout) {
  auto b = EncodeFrame(MakeFrame(MsgType::kMove, 0x01020304, {9, 8, 7}));
  ASSERT_EQ(b.size(), kHeaderSize + 3 + kCrcSize);
  EXPECT_EQ(std::memcmp(b.data(), "PHY1", 4), 0);
  EXPECT_EQ(b[4], 1);
  EXPECT_EQ(b[5], 4);
  EXPECT_EQ(b[8], 0x04);  // little-endian seq
  EXPECT_EQ(b[11], 0x01);
  EXPECT_EQ(b[20], 3);    // payload length
}

TEST(Codec, DatagramRoundTrip) {
  auto f = MakeFrame(MsgType::kTelemetry, 77, Encode(Telemetry{5, 9, 1.5, -2.0, 0.3, 0.2, 0.1, 3, 1, 0, 0.8f}));
  auto b = EncodeFrame(f);
  auto d = DecodeDatagram(b.data(), b.size());
  ASSERT_TRUE(d);
  EXPECT_EQ(d->seq, 77u);
  EXPECT_EQ(d->timestamp_ns, 123456789012345ull);
  auto t = DecodeTelemetry(d->payload);
  ASSERT_TRUE(t);
  EXPECT_EQ(t->session_id, 5u);
  EXPECT_DOUBLE_EQ(t->y, -2.0);
  EXPECT_EQ(t->control_mode, 3);
  EXPECT_FLOAT_EQ(t->min_obstacle, 0.8f);
}

TEST(Codec, DatagramRejectsCorruption) {
  auto b = EncodeFrame(MakeFrame(MsgType::kHeartbeat, 1, {1, 2, 3}));
  for (std::size_t i = 0; i < b.size(); ++i) {
    auto c = b;
    c[i] ^= 0x40;
    EXPECT_FALSE(DecodeDatagram(c.data(), c.size())) << "flip at byte " << i;
  }
  EXPECT_FALSE(DecodeDatagram(b.data(), b.size() - 1));
}

TEST(Codec, StreamByteByByte) {
  StreamDecoder d;
  std::vector<std::uint8_t> all;
  for (std::uint32_t i = 1; i <= 3; ++i) {
    auto b = EncodeFrame(MakeFrame(MsgType::kHeartbeat, i, std::vector<std::uint8_t>(i * 10, 0xAB)));
    all.insert(all.end(), b.begin(), b.end());
  }
  std::vector<std::uint32_t> seqs;
  for (auto byte : all) {
    d.Feed(&byte, 1);
    while (auto f = d.Next()) seqs.push_back(f->seq);
  }
  EXPECT_EQ(seqs, (std::vector<std::uint32_t>{1, 2, 3}));
  EXPECT_EQ(d.buffered(), 0u);
}

TEST(Codec, StreamResyncsAfterGarbageAndCorruptFrame) {
  StreamDecoder d;
  std::vector<std::uint8_t> s = {'x', 'P', 'H', 'Y', 'Z', 0, 1};  // garbage incl. partial magic
  auto bad = EncodeFrame(MakeFrame(MsgType::kHeartbeat, 1, {1, 2, 3}));
  bad[kHeaderSize] ^= 0xFF;  // payload corrupted -> CRC error
  auto good = EncodeFrame(MakeFrame(MsgType::kHeartbeat, 2));
  s.insert(s.end(), bad.begin(), bad.end());
  s.insert(s.end(), good.begin(), good.end());
  d.Feed(s.data(), s.size());
  auto f = d.Next();
  ASSERT_TRUE(f);
  EXPECT_EQ(f->seq, 2u);
  EXPECT_EQ(d.stats().crc_errors, 1u);
  EXPECT_GT(d.stats().resync_bytes, 0u);
  EXPECT_FALSE(d.Next());
}

TEST(Codec, OversizeLengthRejected) {
  auto b = EncodeFrame(MakeFrame(MsgType::kHeartbeat, 1));
  const std::uint32_t big = kMaxPayload + 1;
  std::memcpy(&b[20], &big, 4);
  StreamDecoder d;
  d.Feed(b.data(), b.size());
  EXPECT_FALSE(d.Next());
  EXPECT_EQ(d.stats().bad_headers, 1u);
}

TEST(Codec, FuzzNeverCrashesAndFindsValidFrames) {
  std::mt19937 rng(42);
  StreamDecoder d;
  int valid = 0;
  for (int i = 0; i < 2000; ++i) {
    std::vector<std::uint8_t> junk(rng() % 64);
    for (auto& b : junk) b = static_cast<std::uint8_t>(rng());
    d.Feed(junk.data(), junk.size());
    auto g = EncodeFrame(MakeFrame(MsgType::kHeartbeat, static_cast<std::uint32_t>(i)));
    d.Feed(g.data(), g.size());
    while (d.Next()) ++valid;
  }
  // Random junk can (rarely) swallow a following frame when it contains a fake header.
  EXPECT_GT(valid, 1900);
}

TEST(Payloads, RoundTripAll) {
  auto h = DecodeHello(Encode(Hello{1, 7401, "sdk-client"}));
  ASSERT_TRUE(h);
  EXPECT_EQ(h->client_name, "sdk-client");
  EXPECT_EQ(h->udp_port, 7401);
  auto long_name = DecodeHello(Encode(Hello{1, 0, std::string(50, 'a')}));
  EXPECT_EQ(long_name->client_name.size(), 32u);
  auto m = DecodeMove(Encode(Move{0.25, -1.0, 0.4f, 7}));
  ASSERT_TRUE(m);
  EXPECT_DOUBLE_EQ(m->angular, -1.0);
  EXPECT_EQ(m->priority, 7);
  auto n = DecodeNack(Encode(Nack{9, MsgType::kMove, NackCode::kRateLimited, "slow down"}));
  ASSERT_TRUE(n);
  EXPECT_EQ(n->message, "slow down");
  EXPECT_EQ(n->code, NackCode::kRateLimited);
  EXPECT_FALSE(DecodeMove({1, 2, 3}));
  auto st = DecodeStatus(Encode(Status{2, 1, 0, 1, 2, 3, 4, 5}));
  ASSERT_TRUE(st);
  EXPECT_DOUBLE_EQ(st->angular, 5);
}

TEST(Queue, DropsOldestWhenFull) {
  ThreadSafeQueue<int> q(3);
  for (int i = 0; i < 5; ++i) q.Push(i);
  EXPECT_EQ(q.dropped(), 2u);
  EXPECT_EQ(*q.TryPop(), 2);
}

TEST(Queue, MultiProducerConsumer) {
  ThreadSafeQueue<int> q(0);  // unbounded
  std::atomic<long> sum{0};
  std::atomic<int> got{0};
  std::vector<std::thread> producers;
  for (int p = 0; p < 4; ++p)
    producers.emplace_back([&q] { for (int i = 1; i <= 1000; ++i) q.Push(i); });
  std::thread consumer([&] {
    while (got < 4000) {
      if (auto v = q.PopFor(std::chrono::milliseconds(100))) {
        sum += *v;
        ++got;
      }
    }
  });
  for (auto& t : producers) t.join();
  consumer.join();
  EXPECT_EQ(sum.load(), 4L * 500500);
}

// Same bytes are asserted by sdk/python/tests/test_protocol.py: the C++ gateway and the Python
// SDK are independent implementations, so agreement here pins the wire format.
TEST(Codec, GoldenFrameMatchesPythonSdk) {
  Frame f;
  f.type = MsgType::kMove;
  f.flags = 1;
  f.seq = 7;
  f.timestamp_ns = 1000;
  f.payload = Encode(Move{0.5, -0.25, 0.5f, 3});
  const auto b = EncodeFrame(f);
  static const char* kGolden = "504859310104010007000000e80300000000000015000000000000000000e03f000000000000d0bf0000003f032af73ca1";
  std::string hex;
  char tmp[3];
  for (auto c : b) {
    snprintf(tmp, sizeof(tmp), "%02x", c);
    hex += tmp;
  }
  EXPECT_EQ(hex, kGolden);
}
