#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::core {

/**
 * @brief Computes an IEEE 802.3 CRC-32 over len bytes.
 */
inline uint32_t crc32(const uint8_t* data, size_t len) {
    if (data == nullptr || len == 0u) {
        return 0xFFFFFFFFu ^ 0xFFFFFFFFu;
    }
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0u; i < len; ++i) {
        crc ^= static_cast<uint32_t>(data[i]);
        for (uint8_t bit = 0u; bit < 8u; ++bit) {
            if ((crc & 1u) != 0u) {
                crc = (crc >> 1) ^ 0xEDB88320u;
            } else {
                crc >>= 1;
            }
        }
    }
    return ~crc;
}

/**
 * @brief Computes the 15-bit Neato-style checksum of an LDS02RR 22-byte packet
 * (ten little-endian words from bytes 0..19). Compare with bytes 20..21.
 */
inline uint16_t lidar_checksum15(const uint8_t* pkt22) {
    if (pkt22 == nullptr) {
        return 0u;
    }
    uint32_t chk = 0u;
    for (size_t i = 0u; i < 20u; i += 2u) {
        const uint32_t word = static_cast<uint32_t>(pkt22[i]) |
                              (static_cast<uint32_t>(pkt22[i + 1u]) << 8);
        chk = (chk << 1) + word;
    }
    return static_cast<uint16_t>(((chk & 0x7FFFu) + (chk >> 15)) & 0x7FFFu);
}

/**
 * @brief Computes the 8-bit sum checksum for a BNO085 UART-RVC 19-byte frame (bytes 2..17).
 */
inline uint8_t rvc_checksum8(const uint8_t* frame19) {
    if (frame19 == nullptr) {
        return 0u;
    }
    uint32_t sum = 0u;
    for (size_t i = 2u; i < 18u; ++i) {
        sum += static_cast<uint32_t>(frame19[i]);
    }
    return static_cast<uint8_t>(sum & 0xFFu);
}

}  // namespace perabot::core