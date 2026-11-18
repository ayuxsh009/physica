// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

#include <cstdint>
#include <deque>
#include <optional>
#include <vector>

#include "physica_network/protocol.hpp"

namespace physica_network {

std::vector<std::uint8_t> EncodeFrame(const Frame& f);

// Decodes a single, complete datagram (UDP). Returns nullopt on any error.
std::optional<Frame> DecodeDatagram(const std::uint8_t* data, std::size_t len);

// Incremental decoder for a byte stream (TCP). Feed arbitrary chunks; pull complete frames.
// On a bad magic it scans forward to the next "PHY1" (resynchronisation). Frames with a
// bad CRC, unsupported version, unknown type or oversize length are dropped and counted.
class StreamDecoder {
 public:
  struct Stats {
    std::uint64_t frames = 0;
    std::uint64_t crc_errors = 0;
    std::uint64_t bad_headers = 0;  // version / type / length
    std::uint64_t resync_bytes = 0; // bytes skipped looking for magic
  };

  void Feed(const std::uint8_t* data, std::size_t len);
  // Next complete valid frame, if any. Call repeatedly until nullopt.
  std::optional<Frame> Next();
  const Stats& stats() const { return stats_; }
  std::size_t buffered() const { return buf_.size(); }
  // True if the most recent Next() call dropped a corrupt frame (used to NACK).
  bool last_dropped() const { return last_dropped_; }

 private:
  std::vector<std::uint8_t> buf_;
  Stats stats_;
  bool last_dropped_ = false;
};

}  // namespace physica_network
