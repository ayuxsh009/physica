// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#include "physica_network/frame_codec.hpp"

#include <algorithm>
#include <cstring>

#include "physica_network/crc32.hpp"

namespace physica_network {

std::vector<std::uint8_t> EncodeFrame(const Frame& f) {
  Writer w;
  w.Bytes(kMagic.data(), kMagic.size());
  w.U8(kVersion);
  w.U8(static_cast<std::uint8_t>(f.type));
  w.U16(f.flags);
  w.U32(f.seq);
  w.U64(f.timestamp_ns);
  const auto len = static_cast<std::uint32_t>(std::min(f.payload.size(), kMaxPayload));
  w.U32(len);
  w.Bytes(f.payload.data(), len);
  auto& b = w.buffer();
  w.U32(Crc32(b.data(), b.size()));
  return std::move(b);
}

namespace {
enum class HeaderCheck { kOk, kBad };

struct Header {
  std::uint8_t version, type;
  std::uint16_t flags;
  std::uint32_t seq;
  std::uint64_t ts;
  std::uint32_t len;
};

Header ParseHeader(const std::uint8_t* p) {
  Header h;
  Reader r(p + 4, kHeaderSize - 4);
  r.U8(&h.version);
  r.U8(&h.type);
  r.U16(&h.flags);
  r.U32(&h.seq);
  r.U64(&h.ts);
  r.U32(&h.len);
  return h;
}

bool HeaderValid(const Header& h) {
  return h.version == kVersion && IsKnownType(h.type) && h.len <= kMaxPayload;
}

Frame ToFrame(const Header& h, const std::uint8_t* payload) {
  Frame f;
  f.type = static_cast<MsgType>(h.type);
  f.flags = h.flags;
  f.seq = h.seq;
  f.timestamp_ns = h.ts;
  f.payload.assign(payload, payload + h.len);
  return f;
}
}  // namespace

std::optional<Frame> DecodeDatagram(const std::uint8_t* data, std::size_t len) {
  if (len < kHeaderSize + kCrcSize || std::memcmp(data, kMagic.data(), 4) != 0) return std::nullopt;
  const Header h = ParseHeader(data);
  if (!HeaderValid(h) || len != kHeaderSize + h.len + kCrcSize) return std::nullopt;
  std::uint32_t crc;
  std::memcpy(&crc, data + kHeaderSize + h.len, 4);
  if (crc != Crc32(data, kHeaderSize + h.len)) return std::nullopt;
  return ToFrame(h, data + kHeaderSize);
}

void StreamDecoder::Feed(const std::uint8_t* data, std::size_t len) {
  buf_.insert(buf_.end(), data, data + len);
}

std::optional<Frame> StreamDecoder::Next() {
  last_dropped_ = false;
  while (true) {
    // 1. Align the buffer on a magic. If none is present, keep only the last 3 bytes
    //    (a magic may be split across reads) and wait for more data.
    if (buf_.size() < kMagic.size()) return std::nullopt;
    if (std::memcmp(buf_.data(), kMagic.data(), kMagic.size()) != 0) {
      auto it = std::search(buf_.begin() + 1, buf_.end(), kMagic.begin(), kMagic.end());
      std::size_t skip = static_cast<std::size_t>(it - buf_.begin());
      if (it == buf_.end()) skip = buf_.size() - (kMagic.size() - 1);
      stats_.resync_bytes += skip;
      buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(skip));
      continue;
    }
    if (buf_.size() < kHeaderSize) return std::nullopt;
    const Header h = ParseHeader(buf_.data());
    if (!HeaderValid(h)) {
      ++stats_.bad_headers;
      last_dropped_ = true;
      buf_.erase(buf_.begin());  // skip this magic, resync on the next one
      continue;
    }
    const std::size_t total = kHeaderSize + h.len + kCrcSize;
    if (buf_.size() < total) return std::nullopt;
    std::uint32_t crc;
    std::memcpy(&crc, buf_.data() + kHeaderSize + h.len, 4);
    if (crc != Crc32(buf_.data(), kHeaderSize + h.len)) {
      ++stats_.crc_errors;
      last_dropped_ = true;
      buf_.erase(buf_.begin());
      continue;
    }
    Frame f = ToFrame(h, buf_.data() + kHeaderSize);
    buf_.erase(buf_.begin(), buf_.begin() + static_cast<std::ptrdiff_t>(total));
    ++stats_.frames;
    return f;
  }
}

}  // namespace physica_network
