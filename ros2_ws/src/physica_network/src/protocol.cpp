// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_network/protocol.hpp"

#include <cstring>

namespace physica_network {

static_assert(sizeof(float) == 4 && sizeof(double) == 8, "IEEE-754 floats required");
#if defined(__BYTE_ORDER__) && __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error "physica_network assumes a little-endian host"
#endif

const char* ToString(MsgType t) {
  switch (t) {
    case MsgType::kHello: return "HELLO";
    case MsgType::kHelloAck: return "HELLO_ACK";
    case MsgType::kHeartbeat: return "HEARTBEAT";
    case MsgType::kMove: return "MOVE";
    case MsgType::kStatusReq: return "STATUS_REQ";
    case MsgType::kStatus: return "STATUS";
    case MsgType::kEstop: return "ESTOP";
    case MsgType::kAck: return "ACK";
    case MsgType::kNack: return "NACK";
    case MsgType::kTelemetry: return "TELEMETRY";
    case MsgType::kEcho: return "ECHO";
    case MsgType::kBye: return "BYE";
    case MsgType::kSetMode: return "SET_MODE";
  }
  return "UNKNOWN";
}

bool IsKnownType(std::uint8_t t) { return t >= 1 && t <= 13; }

void Writer::U16(std::uint16_t v) { Bytes(&v, 2); }
void Writer::U32(std::uint32_t v) { Bytes(&v, 4); }
void Writer::U64(std::uint64_t v) { Bytes(&v, 8); }
void Writer::F32(float v) { Bytes(&v, 4); }
void Writer::F64(double v) { Bytes(&v, 8); }
void Writer::Bytes(const void* p, std::size_t n) {
  const auto* b = static_cast<const std::uint8_t*>(p);
  buf_.insert(buf_.end(), b, b + n);
}
void Writer::FixedString(const std::string& s, std::size_t n) {
  for (std::size_t i = 0; i < n; ++i) buf_.push_back(i < s.size() ? static_cast<std::uint8_t>(s[i]) : 0);
}

bool Reader::Take(void* out, std::size_t k) {
  if (n_ - off_ < k) return false;
  std::memcpy(out, p_ + off_, k);
  off_ += k;
  return true;
}
bool Reader::U8(std::uint8_t* v) { return Take(v, 1); }
bool Reader::U16(std::uint16_t* v) { return Take(v, 2); }
bool Reader::U32(std::uint32_t* v) { return Take(v, 4); }
bool Reader::U64(std::uint64_t* v) { return Take(v, 8); }
bool Reader::F32(float* v) { return Take(v, 4); }
bool Reader::F64(double* v) { return Take(v, 8); }
bool Reader::FixedString(std::size_t n, std::string* s) {
  if (n_ - off_ < n) return false;
  const char* c = reinterpret_cast<const char*>(p_ + off_);
  s->assign(c, strnlen(c, n));
  off_ += n;
  return true;
}
std::string Reader::Rest() {
  std::string s(reinterpret_cast<const char*>(p_ + off_), n_ - off_);
  off_ = n_;
  return s;
}

std::vector<std::uint8_t> Encode(const Hello& m) {
  Writer w;
  w.U16(m.client_version);
  w.U16(m.udp_port);
  w.FixedString(m.client_name, 32);
  return std::move(w.buffer());
}
std::optional<Hello> DecodeHello(const std::vector<std::uint8_t>& p) {
  Reader r(p);
  Hello m;
  if (p.size() != 36 || !r.U16(&m.client_version) || !r.U16(&m.udp_port) || !r.FixedString(32, &m.client_name))
    return std::nullopt;
  return m;
}

std::vector<std::uint8_t> Encode(const HelloAck& m) {
  Writer w;
  w.U32(m.session_id);
  w.U16(m.heartbeat_ms);
  w.U16(m.timeout_ms);
  return std::move(w.buffer());
}
std::optional<HelloAck> DecodeHelloAck(const std::vector<std::uint8_t>& p) {
  Reader r(p);
  HelloAck m;
  if (p.size() != 8 || !r.U32(&m.session_id) || !r.U16(&m.heartbeat_ms) || !r.U16(&m.timeout_ms))
    return std::nullopt;
  return m;
}

std::vector<std::uint8_t> Encode(const Move& m) {
  Writer w;
  w.F64(m.linear);
  w.F64(m.angular);
  w.F32(m.ttl_s);
  w.U8(m.priority);
  return std::move(w.buffer());
}
std::optional<Move> DecodeMove(const std::vector<std::uint8_t>& p) {
  Reader r(p);
  Move m;
  if (p.size() != 21 || !r.F64(&m.linear) || !r.F64(&m.angular) || !r.F32(&m.ttl_s) || !r.U8(&m.priority))
    return std::nullopt;
  return m;
}

std::vector<std::uint8_t> Encode(const Status& m) {
  Writer w;
  w.U8(m.control_mode);
  w.U8(m.safety_level);
  w.U8(m.estop_latched);
  for (double v : {m.x, m.y, m.theta, m.linear, m.angular}) w.F64(v);
  return std::move(w.buffer());
}
std::optional<Status> DecodeStatus(const std::vector<std::uint8_t>& p) {
  Reader r(p);
  Status m;
  if (p.size() != 43 || !r.U8(&m.control_mode) || !r.U8(&m.safety_level) || !r.U8(&m.estop_latched) ||
      !r.F64(&m.x) || !r.F64(&m.y) || !r.F64(&m.theta) || !r.F64(&m.linear) || !r.F64(&m.angular))
    return std::nullopt;
  return m;
}

std::vector<std::uint8_t> Encode(const Ack& m) {
  Writer w;
  w.U32(m.seq);
  w.U8(static_cast<std::uint8_t>(m.type));
  return std::move(w.buffer());
}
std::optional<Ack> DecodeAck(const std::vector<std::uint8_t>& p) {
  Reader r(p);
  Ack m;
  std::uint8_t t;
  if (p.size() != 5 || !r.U32(&m.seq) || !r.U8(&t)) return std::nullopt;
  m.type = static_cast<MsgType>(t);
  return m;
}

std::vector<std::uint8_t> Encode(const Nack& m) {
  Writer w;
  w.U32(m.seq);
  w.U8(static_cast<std::uint8_t>(m.type));
  w.U8(static_cast<std::uint8_t>(m.code));
  w.Bytes(m.message.data(), std::min<std::size_t>(m.message.size(), 256));
  return std::move(w.buffer());
}
std::optional<Nack> DecodeNack(const std::vector<std::uint8_t>& p) {
  Reader r(p);
  Nack m;
  std::uint8_t t, c;
  if (p.size() < 6 || !r.U32(&m.seq) || !r.U8(&t) || !r.U8(&c)) return std::nullopt;
  m.type = static_cast<MsgType>(t);
  m.code = static_cast<NackCode>(c);
  m.message = r.Rest();
  return m;
}

std::vector<std::uint8_t> Encode(const Telemetry& m) {
  Writer w;
  w.U32(m.session_id);
  w.U64(m.sequence);
  for (double v : {m.x, m.y, m.theta, m.linear, m.angular}) w.F64(v);
  w.U8(m.control_mode);
  w.U8(m.safety_level);
  w.U8(m.estop_latched);
  w.F32(m.min_obstacle);
  return std::move(w.buffer());
}
std::optional<Telemetry> DecodeTelemetry(const std::vector<std::uint8_t>& p) {
  Reader r(p);
  Telemetry m;
  if (p.size() != 59 || !r.U32(&m.session_id) || !r.U64(&m.sequence) || !r.F64(&m.x) || !r.F64(&m.y) ||
      !r.F64(&m.theta) || !r.F64(&m.linear) || !r.F64(&m.angular) || !r.U8(&m.control_mode) ||
      !r.U8(&m.safety_level) || !r.U8(&m.estop_latched) || !r.F32(&m.min_obstacle))
    return std::nullopt;
  return m;
}

}  // namespace physica_network
