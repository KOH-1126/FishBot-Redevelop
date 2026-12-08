#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>

// FBRQ/FBRA v1, big-endian integers. Separate from XRCE traffic and lidar UDP.
namespace AgentDiscovery {
constexpr size_t requestSize = 10;
constexpr size_t replySize = 12;

inline void request(uint8_t* data, uint8_t domain, uint32_t nonce) {
    std::memcpy(data, "FBRQ", 4);
    data[4] = 1;
    data[5] = domain;
    for (unsigned i = 0; i < 4; ++i) data[6+i] = uint8_t(nonce >> (24-8*i));
}

inline bool reply(const uint8_t* data, size_t size, uint8_t domain,
                  uint32_t nonce, uint16_t& port) {
    if (size != replySize || !nonce || std::memcmp(data, "FBRA", 4) != 0 ||
        data[4] != 1 || data[5] != domain) return false;
    for (unsigned i = 0; i < 4; ++i) {
        if (data[6+i] != uint8_t(nonce >> (24-8*i))) return false;
    }
    const uint16_t candidate = uint16_t(data[10]) << 8 | data[11];
    if (candidate < 1024) return false;
    port = candidate;
    return true;
}
}
