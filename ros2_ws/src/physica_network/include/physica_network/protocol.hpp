// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
//
// Physica wire protocol v1 (full spec: docs/COMMUNICATION_PROTOCOL.md).
//
//   offset size field
//   0      4    magic "PHY1"
//   4      1    version (1)
//   5      1    type (MsgType)
//   6      2    flags (reserved, 0)
//   8      4    seq          (sender's sequence number)
//   12     8    timestamp_ns (sender's CLOCK_MONOTONIC; only meaningful on the same host)
//   20     4    payload_len  (<= kMaxPayload)
//   24     n    payload
//   24+n   4    crc32 (IEEE 802.3) over bytes [0, 24+n)
//
// All integers and floats are little-endian. Same framing on TCP and UDP.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace physica_network {

constexpr std::array<std::uint8_t, 4> kMagic = {'P', 'H', 'Y', '1'};
constexpr std::uint8_t kVersion = 1;
constexpr std::size_t kHeaderSize = 24;
constexpr std::size_t kCrcSize = 4;
constexpr std::size_t kMaxPayload = 4096;

enum class MsgType : std::uint8_t {
  kHello = 1,
  kHelloAck = 2,
  kHeartbeat = 3,
  kMove = 4,
  kStatusReq = 5,
  kStatus = 6,
  kEstop = 7,
  kAck = 8,
  kNack = 9,
  kTelemetry = 10,
  kEcho = 11,
  kBye = 12,
  kSetMode = 13,
};

enum class NackCode : std::uint8_t {
  kBadFrame = 1,
  kNoSession = 2,
  kInvalidValue = 3,
  kRejected = 4,
  kRateLimited = 5,
  kUnknownType = 6,
  kUnavailable = 7,
};

const char* ToString(MsgType t);
bool IsKnownType(std::uint8_t t);

struct Frame {
  MsgType type = MsgType::kHeartbeat;
  std::uint16_t flags = 0;
  std::uint32_t seq = 0;
  std::uint64_t timestamp_ns = 0;
  std::vector<std::uint8_t> payload;
};

// ---- little-endian helpers -------------------------------------------------------------
class Writer {
 public:
  void U8(std::uint8_t v) { buf_.push_back(v); }
  void U16(std::uint16_t v);
  void U32(std::uint32_t v);
  void U64(std::uint64_t v);
  void F32(float v);
  void F64(double v);
  void Bytes(const void* p, std::size_t n);
  void FixedString(const std::string& s, std::size_t n);  // zero-padded / truncated
  std::vector<std::uint8_t>& buffer() { return buf_; }

 private:
  std::vector<std::uint8_t> buf_;
};

class Reader {
 public:
  Reader(const std::uint8_t* p, std::size_t n) : p_(p), n_(n) {}
  explicit Reader(const std::vector<std::uint8_t>& v) : Reader(v.data(), v.size()) {}
  bool U8(std::uint8_t* v);
  bool U16(std::uint16_t* v);
  bool U32(std::uint32_t* v);
  bool U64(std::uint64_t* v);
  bool F32(float* v);
  bool F64(double* v);
  bool FixedString(std::size_t n, std::string* s);
  std::string Rest();
  std::size_t remaining() const { return n_ - off_; }

 private:
  bool Take(void* out, std::size_t k);
  const std::uint8_t* p_;
  std::size_t n_;
  std::size_t off_ = 0;
};

// ---- payloads --------------------------------------------------------------------------
struct Hello {
  std::uint16_t client_version = 1;
  std::uint16_t udp_port = 0;  // 0 = no telemetry stream
  std::string client_name;     // up to 32 bytes
};
struct HelloAck {
  std::uint32_t session_id = 0;
  std::uint16_t heartbeat_ms = 500;
  std::uint16_t timeout_ms = 2000;
};
struct Move {
  double linear = 0.0;   // m/s
  double angular = 0.0;  // rad/s
  float ttl_s = 0.5f;
  std::uint8_t priority = 0;
};
struct Status {
  std::uint8_t control_mode = 0;
  std::uint8_t safety_level = 0;
  std::uint8_t estop_latched = 0;
  double x = 0, y = 0, theta = 0, linear = 0, angular = 0;
};
struct Ack {
  std::uint32_t seq = 0;
  MsgType type = MsgType::kAck;
};
struct Nack {
  std::uint32_t seq = 0;
  MsgType type = MsgType::kNack;
  NackCode code = NackCode::kBadFrame;
  std::string message;
};
struct Telemetry {
  std::uint32_t session_id = 0;
  std::uint64_t sequence = 0;
  double x = 0, y = 0, theta = 0, linear = 0, angular = 0;
  std::uint8_t control_mode = 0, safety_level = 0, estop_latched = 0;
  float min_obstacle = -1.0f;
};

std::vector<std::uint8_t> Encode(const Hello& m);
std::vector<std::uint8_t> Encode(const HelloAck& m);
std::vector<std::uint8_t> Encode(const Move& m);
std::vector<std::uint8_t> Encode(const Status& m);
std::vector<std::uint8_t> Encode(const Ack& m);
std::vector<std::uint8_t> Encode(const Nack& m);
std::vector<std::uint8_t> Encode(const Telemetry& m);
std::optional<Hello> DecodeHello(const std::vector<std::uint8_t>& p);
std::optional<HelloAck> DecodeHelloAck(const std::vector<std::uint8_t>& p);
std::optional<Move> DecodeMove(const std::vector<std::uint8_t>& p);
std::optional<Status> DecodeStatus(const std::vector<std::uint8_t>& p);
std::optional<Ack> DecodeAck(const std::vector<std::uint8_t>& p);
std::optional<Nack> DecodeNack(const std::vector<std::uint8_t>& p);
std::optional<Telemetry> DecodeTelemetry(const std::vector<std::uint8_t>& p);

}  // namespace physica_network
