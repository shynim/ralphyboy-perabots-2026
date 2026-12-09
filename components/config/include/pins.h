#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::config::pins {

// ---------------------------------------------------------------------------
// ESP32-S3 N16R8 direct GPIO assignments
// ---------------------------------------------------------------------------
inline constexpr int abort_btn_gpio = 0;          // Strap pin: active low with pull-up
inline constexpr int colour_ldr_adc_gpio = 1;     // ADC1 channel 0: 3.3V -> LDR -> pin -> 10k -> GND
// TB6612 channel A is wired to the RIGHT motor and B to the LEFT (found 3 Dec 2026 on the
// motors bench; wires not reachable), so left/right are swapped here and in the dir bits below.
inline constexpr int motor_pwm_left_gpio = 21;    // TB6612 PWMB -> left motor, LEDC 20 kHz
inline constexpr int servo_grip_gpio = 3;         // Strap pin: LEDC 50 Hz + 10k pull-down
inline constexpr int qtr_gpio[8] = {4, 5, 6, 7, 15, 16, 17, 18}; // QTR-8RC channels 1..8 (GPIO edge IRQ, no pulls)

inline constexpr int i2c0_sda_gpio = 8;           // I2C0 SDA (4.7k pull-up to 3.3V)
inline constexpr int i2c0_scl_gpio = 9;           // I2C0 SCL (4.7k pull-up to 3.3V)

inline constexpr int sonar_echo_front_gpio = 10;  // MCPWM0 capture 0 (level-shifted to 3.3V)
inline constexpr int sonar_echo_fl_gpio = 11;     // MCPWM0 capture 1 (level-shifted to 3.3V)
inline constexpr int sonar_echo_fr_gpio = 12;     // MCPWM0 capture 2 (level-shifted to 3.3V)
inline constexpr int sonar_echo_left_gpio = 13;   // MCPWM1 capture 0 (level-shifted to 3.3V)
inline constexpr int sonar_echo_right_gpio = 14;  // MCPWM1 capture 1 (level-shifted to 3.3V)

inline constexpr int lidar_uart_rx_gpio = 19;     // UART1 RX from LDS02RR TX (115200 baud)
inline constexpr int lidar_uart_tx_gpio = -1;     // Unconnected RX-only link
inline constexpr int imu_uart_rx_gpio = 20;       // UART2 RX from BNO085 UART-RVC (115200 baud, P0=3.3V)
inline constexpr int imu_uart_tx_gpio = -1;       // Unconnected RX-only link
inline constexpr int motor_pwm_right_gpio = 2;    // TB6612 PWMA -> right motor, LEDC 20 kHz

inline constexpr int enc_left_a_gpio = 38;        // PCNT unit 0 channel A (3.3V encoder)
inline constexpr int enc_left_b_gpio = 39;        // PCNT unit 0 channel B (3.3V encoder)
inline constexpr int enc_right_a_gpio = 40;       // PCNT unit 1 channel A (3.3V encoder)
inline constexpr int enc_right_b_gpio = 41;       // PCNT unit 1 channel B (3.3V encoder)

inline constexpr int rgb_chain_din_gpio = 42;     // RMT WS2812 data out: LED0/1 setup, LED2 colour sensor
inline constexpr int uart0_tx_gpio = 43;          // Console / bench log TX
inline constexpr int uart0_rx_gpio = 44;          // Console / bench log RX

inline constexpr int strap_unused_45_gpio = 45;   // Strap pin: keep unconnected
inline constexpr int strap_unused_46_gpio = 46;   // Strap pin: keep unconnected

inline constexpr int lidar_motor_pwm_gpio = 47;   // LEDC 20 kHz to MOSFET gate (10k pull-down)
inline constexpr int servo_lift_gpio = 48;        // LEDC 50 Hz + 10k pull-down (also bench marker pin)

// ---------------------------------------------------------------------------
// Peripheral indices, buses, channels & frequencies
// ---------------------------------------------------------------------------
inline constexpr int lidar_uart_port = 1;
inline constexpr int imu_uart_port = 2;
inline constexpr uint32_t lidar_uart_baud = 115200u;
inline constexpr uint32_t imu_uart_baud = 115200u;
inline constexpr uint32_t console_uart_baud = 921600u;

inline constexpr int i2c0_port = 0;
inline constexpr uint32_t i2c0_freq_hz = 400000u;
inline constexpr uint8_t mcp23017_addr = 0x20u;

inline constexpr int adc1_unit_idx = 1;
inline constexpr int colour_ldr_adc_channel = 0;  // ADC1_CH0 on GPIO1

inline constexpr int pcnt_unit_left = 0;
inline constexpr int pcnt_unit_right = 1;

inline constexpr uint32_t motor_pwm_freq_hz = 20000u;
inline constexpr uint32_t lidar_motor_pwm_freq_hz = 20000u;
inline constexpr uint32_t servo_pwm_freq_hz = 50u;
inline constexpr uint8_t pwm_resolution_bits = 11u;
inline constexpr uint8_t servo_pwm_resolution_bits = 14u;  // 1.2 us steps at 50 Hz

inline constexpr int ledc_ch_motor_left = 0;
inline constexpr int ledc_ch_motor_right = 1;
inline constexpr int ledc_ch_lidar_motor = 2;
inline constexpr int ledc_ch_servo_grip = 3;
inline constexpr int ledc_ch_servo_lift = 4;

// Chain order confirmed by the user 7 Dec: 0 and 1 = the 2 setup LEDs, 2 = the colour sensor's LED (LDR beside it).
inline constexpr size_t rgb_chain_count = 3;
inline constexpr size_t rgb_idx_task_led = 0;       // the setup / state LED (task select, phase colour)
inline constexpr size_t rgb_idx_colour_sensor = 2;
static_assert(rgb_idx_colour_sensor < rgb_chain_count && rgb_idx_task_led < rgb_chain_count, "LED index past the chain");

// ---------------------------------------------------------------------------
// MCP23017 expander (0x20) port A and port B bit assignments
// ---------------------------------------------------------------------------
inline constexpr uint8_t mcp_trig_front_bit = (1u << 0);  // A0
inline constexpr uint8_t mcp_trig_fl_bit = (1u << 1);     // A1 (front-left 45 deg)
inline constexpr uint8_t mcp_trig_fr_bit = (1u << 2);     // A2 (front-right 45 deg)
inline constexpr uint8_t mcp_trig_left_bit = (1u << 3);   // A3
inline constexpr uint8_t mcp_trig_right_bit = (1u << 4);  // A4
inline constexpr uint8_t mcp_stby_bit = (1u << 5);        // A5 (TB6612 STBY, 10k pull-down)
inline constexpr uint8_t mcp_qtr_led_bit = (1u << 6);    // A6 QTR-8RC LEDON (high = emitters on; board pull-up)
inline constexpr uint8_t mcp_port_a_unused_mask = (1u << 7);

// Task buttons are capacitive touch modules (TTP223-style, push-pull output), not push buttons.
inline constexpr uint8_t mcp_btn_task1_bit = (1u << 6);   // B6 touch button 1
inline constexpr uint8_t mcp_btn_task2_bit = (1u << 7);   // B7 touch button 2
inline constexpr bool mcp_btn_active_high = true;         // TTP223 default: output HIGH while touched
inline constexpr uint8_t mcp_port_b_unused_mask = (1u << 0) | (1u << 1);  // B0/B1 free (old push buttons)
inline constexpr uint8_t mcp_ain1_bit = (1u << 2);        // B2 TB6612 AIN1 (right motor, see above)
inline constexpr uint8_t mcp_ain2_bit = (1u << 3);        // B3 TB6612 AIN2
inline constexpr uint8_t mcp_bin1_bit = (1u << 4);        // B4 TB6612 BIN1 (left motor)
inline constexpr uint8_t mcp_bin2_bit = (1u << 5);        // B5 TB6612 BIN2
// Direction bits per wheel: IN1 high + IN2 low = that wheel drives the robot forward.
inline constexpr uint8_t mcp_left_in1_bit = mcp_bin1_bit;
inline constexpr uint8_t mcp_left_in2_bit = mcp_bin2_bit;
inline constexpr uint8_t mcp_right_in1_bit = mcp_ain1_bit;
inline constexpr uint8_t mcp_right_in2_bit = mcp_ain2_bit;
inline constexpr uint8_t mcp_port_b_spare_mask = (1u << 6) | (1u << 7);

}  // namespace perabot::config::pins