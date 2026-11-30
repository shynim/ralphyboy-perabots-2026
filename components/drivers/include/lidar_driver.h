#pragma once
#include <stdint.h>
#include "driver/uart.h"
#include "driver/ledc.h"
#include "lidar_parser.h"

class LidarDriver {
public:
  uint32_t good_packets() const { return parser_.good_packets(); }
  uint32_t bad_checksums() const { return parser_.bad_checksums(); }
  bool init(int uart_num, int rx_pin, int tx_pin, uint32_t baud,
            int motor_pwm_pin, uint32_t pwm_freq, uint8_t pwm_bits);
  void set_motor_duty_8bit(uint8_t duty);
  void step(int64_t now_us);
  bool latest(LidarPacketSample& out) const;
  void safe();

private:
  uart_port_t uart_port_ = UART_NUM_1;
  int motor_pin_ = -1;
  uint8_t pwm_bits_ = 8;
  ledc_channel_t ledc_ch_ = LEDC_CHANNEL_0;
  LidarParser parser_{};
  LidarPacketSample latest_{};
  bool has_sample_ = false;
};
