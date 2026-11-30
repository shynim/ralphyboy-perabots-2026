#pragma once
#include <stddef.h>
#include <stdint.h>
#include "types.h"

class LidarParser {
public:
  static constexpr size_t PACKET_SIZE = 22;

  void reset();
  bool push_byte(uint8_t byte, int64_t now_us, LidarPacketSample& out);

  uint32_t good_packets() const { return good_packets_; }
  uint32_t bad_checksums() const { return bad_checksums_; }

private:
  static bool checksum_valid(const uint8_t pkt[PACKET_SIZE]);
  bool decode_packet(const uint8_t pkt[PACKET_SIZE], int64_t now_us, LidarPacketSample& out);

  uint8_t buf_[PACKET_SIZE]{};
  size_t idx_ = 0;
  bool in_packet_ = false;
  uint32_t seq_ = 0;
  uint32_t good_packets_ = 0;
  uint32_t bad_checksums_ = 0;
};
