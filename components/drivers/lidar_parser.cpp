#include "lidar_parser.h"

void LidarParser::reset() {
  idx_ = 0;
  in_packet_ = false;
}

bool LidarParser::checksum_valid(const uint8_t pkt[PACKET_SIZE]) {
  uint16_t words[10];
  for (int i = 0; i < 10; i++) {
    words[i] = static_cast<uint16_t>(pkt[2 * i]) |
               (static_cast<uint16_t>(pkt[2 * i + 1]) << 8);
  }

  uint32_t chk32 = 0;
  for (int i = 0; i < 10; i++) {
    chk32 = (chk32 << 1) + words[i];
  }

  uint16_t calc = static_cast<uint16_t>(((chk32 & 0x7FFF) + (chk32 >> 15)) & 0x7FFF);
  uint16_t recv = static_cast<uint16_t>(pkt[20]) |
                    (static_cast<uint16_t>(pkt[21]) << 8);
  return calc == recv;
}

bool LidarParser::decode_packet(const uint8_t pkt[PACKET_SIZE], int64_t now_us, LidarPacketSample& out) {
  if (pkt[1] < 0xA0) {
    return false;
  }

  int base_angle = (static_cast<int>(pkt[1]) - 0xA0) * 4;
  if (base_angle >= 360) {
    return false;
  }

  uint16_t raw_speed = static_cast<uint16_t>(pkt[2]) |
                       (static_cast<uint16_t>(pkt[3]) << 8);
  float rpm = static_cast<float>(raw_speed) / 64.0f;

  static constexpr int kOffsets[4] = {4, 8, 12, 16};
  LidarPacketSample sample{};
  sample.seq = ++seq_;
  sample.capture_us = now_us;
  sample.index = pkt[1];
  sample.rpm = rpm;
  sample.point_count = 4;

  for (int i = 0; i < 4; i++) {
    int angle_deg = base_angle + i;
    int o = kOffsets[i];
    bool invalid = (pkt[o + 1] & 0x80) != 0;
    bool weak = (pkt[o + 1] & 0x40) != 0;
    uint16_t dist_mm = static_cast<uint16_t>(((pkt[o + 1] & 0x3F) << 8) | pkt[o]);
    uint16_t strength = static_cast<uint16_t>(pkt[o + 2]) |
                          (static_cast<uint16_t>(pkt[o + 3]) << 8);

    sample.points[i].angle_deg = static_cast<uint16_t>(angle_deg < 360 ? angle_deg : angle_deg % 360);
    sample.points[i].dist_mm = dist_mm;
    sample.points[i].strength = strength;
    sample.points[i].valid = (!invalid && angle_deg < 360);
    sample.points[i].weak = weak;
  }

  sample.good_packets = ++good_packets_;
  sample.bad_checksums = bad_checksums_;
  out = sample;
  return true;
}

bool LidarParser::push_byte(uint8_t byte, int64_t now_us, LidarPacketSample& out) {
  if (!in_packet_) {
    if (byte == 0xFA) {
      idx_ = 0;
      buf_[idx_++] = byte;
      in_packet_ = true;
    }
    return false;
  }

  buf_[idx_++] = byte;
  if (idx_ < PACKET_SIZE) {
    return false;
  }

  idx_ = 0;
  in_packet_ = false;

  if (!checksum_valid(buf_)) {
    bad_checksums_++;
    return false;
  }

  return decode_packet(buf_, now_us, out);
}
