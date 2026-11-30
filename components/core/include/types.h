#pragma once
#include <stdint.h>

enum class HealthState : uint8_t {
  OK = 0,
  DEGRADED = 1,
  FAILED = 2
};

struct HealthReport {
  uint8_t device_id = 0;
  HealthState state = HealthState::OK;
  int64_t last_sample_us = 0;
  uint32_t error_count = 0;
};

struct LidarPoint {
  uint16_t angle_deg = 0;
  uint16_t dist_mm = 0;
  uint16_t strength = 0;
  bool valid = false;
  bool weak = false;
};

struct LidarPacketSample {
  uint32_t seq = 0;
  int64_t capture_us = 0;
  uint8_t index = 0;
  float rpm = 0.0f;
  uint8_t point_count = 0;
  LidarPoint points[4];
  uint32_t good_packets = 0;
  uint32_t bad_checksums = 0;
};
