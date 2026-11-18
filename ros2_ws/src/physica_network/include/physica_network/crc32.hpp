// Copyright 2026 Physica contributors. Licensed under the Apache License, Version 2.0.
#pragma once

#include <cstddef>
#include <cstdint>

namespace physica_network {

// CRC-32 (IEEE 802.3, reflected, poly 0xEDB88320, init/xorout 0xFFFFFFFF), the same as
// zlib.crc32 / binascii.crc32 in Python. Table-driven.
std::uint32_t Crc32(const void* data, std::size_t len, std::uint32_t crc = 0);

}  // namespace physica_network
