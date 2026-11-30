#include "lidar_driver.h"
#include "esp_log.h"

namespace {
constexpr const char* TAG = "LIDAR_DRV";
}

bool LidarDriver::init(int uart_num, int rx_pin, int tx_pin, uint32_t baud,
                       int motor_pwm_pin, uint32_t pwm_freq, uint8_t pwm_bits) {
  uart_port_ = static_cast<uart_port_t>(uart_num);
  motor_pin_ = motor_pwm_pin;
  pwm_bits_ = pwm_bits;
  parser_.reset();
  has_sample_ = false;

  if (motor_pin_ >= 0) {
    ledc_timer_config_t timer_cfg = {};
    timer_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_cfg.duty_resolution = static_cast<ledc_timer_bit_t>(pwm_bits_);
    timer_cfg.timer_num = LEDC_TIMER_0;
    timer_cfg.freq_hz = pwm_freq;
    timer_cfg.clk_cfg = LEDC_AUTO_CLK;
    if (ledc_timer_config(&timer_cfg) != ESP_OK) {
      ESP_LOGE(TAG, "LEDC timer config failed");
      return false;
    }

    ledc_channel_config_t ch_cfg = {};
    ch_cfg.gpio_num = motor_pin_;
    ch_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    ch_cfg.channel = ledc_ch_;
    ch_cfg.intr_type = LEDC_INTR_DISABLE;
    ch_cfg.timer_sel = LEDC_TIMER_0;
    ch_cfg.duty = 0;
    ch_cfg.hpoint = 0;
    if (ledc_channel_config(&ch_cfg) != ESP_OK) {
      ESP_LOGE(TAG, "LEDC channel config failed");
      return false;
    }
  }

  uart_config_t uart_cfg = {};
  uart_cfg.baud_rate = static_cast<int>(baud);
  uart_cfg.data_bits = UART_DATA_8_BITS;
  uart_cfg.parity = UART_PARITY_DISABLE;
  uart_cfg.stop_bits = UART_STOP_BITS_1;
  uart_cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  uart_cfg.source_clk = UART_SCLK_DEFAULT;

  if (uart_param_config(uart_port_, &uart_cfg) != ESP_OK) {
    ESP_LOGE(TAG, "UART param config failed");
    return false;
  }

  int tx_io = (tx_pin >= 0) ? tx_pin : UART_PIN_NO_CHANGE;
  if (uart_set_pin(uart_port_, tx_io, rx_pin, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK) {
    ESP_LOGE(TAG, "UART set pin failed");
    return false;
  }

  if (uart_driver_install(uart_port_, 2048, 0, 0, nullptr, 0) != ESP_OK) {
    ESP_LOGE(TAG, "UART driver install failed");
    return false;
  }

  return true;
}

void LidarDriver::set_motor_duty_8bit(uint8_t duty) {
  if (motor_pin_ < 0) return;
  uint32_t max_val = (1U << pwm_bits_) - 1U;
  uint32_t scaled = (max_val == 255U)
      ? duty
      : ((static_cast<uint32_t>(duty) * max_val) / 255U);
  ledc_set_duty(LEDC_LOW_SPEED_MODE, ledc_ch_, scaled);
  ledc_update_duty(LEDC_LOW_SPEED_MODE, ledc_ch_);
}

void LidarDriver::step(int64_t now_us) {
  uint8_t buf[128];
  int len = uart_read_bytes(uart_port_, buf, sizeof(buf), 0);
  if (len <= 0) return;

  LidarPacketSample sample{};
  for (int i = 0; i < len; ++i) {
    if (parser_.push_byte(buf[i], now_us, sample)) {
      latest_ = sample;
      has_sample_ = true;
    }
  }
}

bool LidarDriver::latest(LidarPacketSample& out) const {
  if (!has_sample_) return false;
  out = latest_;
  return true;
}

void LidarDriver::safe() {
  set_motor_duty_8bit(0);
}
