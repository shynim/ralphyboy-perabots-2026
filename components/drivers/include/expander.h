#pragma once

#include <cstdint>

#include "driver_io.h"
#include "pins.h"
#include "types.h"

namespace perabot::drivers {

class expander_driver {
public:
    static constexpr uint8_t k_iodira = 0x00u;
    static constexpr uint8_t k_iodirb = 0x01u;
    static constexpr uint8_t k_gpiob = 0x13u;
    static constexpr uint8_t k_olata = 0x14u;
    static constexpr uint8_t k_olatb = 0x15u;

    static constexpr uint8_t k_stby_mask = static_cast<uint8_t>(1u << 5);
    static constexpr uint8_t k_left_in1_mask = config::pins::mcp_left_in1_bit;
    static constexpr uint8_t k_left_in2_mask = config::pins::mcp_left_in2_bit;
    static constexpr uint8_t k_right_in1_mask = config::pins::mcp_right_in1_bit;
    static constexpr uint8_t k_right_in2_mask = config::pins::mcp_right_in2_bit;

    bool init(register_bus* bus, uint8_t addr, uint8_t iodira_mask = 0x80u, uint8_t iodirb_mask = 0xC3u) noexcept;
    void step(uint64_t now_us) noexcept;

    bool set_trigger(uint8_t sonar_idx, bool high) noexcept;
    bool set_stby(bool enabled) noexcept;
    bool set_qtr_led(bool on) noexcept;  // A6 QTR LEDON (off from init)
    bool apply_direction(const core::dir_request& req,
                         core::dir_applied& applied_out,
                         uint64_t now_us) noexcept;

    uint8_t read_port_b_inputs() const noexcept { return last_port_b_; }
    uint8_t shadow_porta() const noexcept { return shadow_porta_; }
    uint8_t shadow_portb() const noexcept { return shadow_portb_; }

    core::health_report health() const noexcept;
    void safe() noexcept;

private:
    bool flush_outputs() noexcept;
    bool verify_and_recover(uint64_t now_us) noexcept;

    register_bus* bus_{nullptr};
    uint8_t addr_{0x20u};
    uint8_t iodira_mask_{0x80u};
    uint8_t iodirb_mask_{0xC3u};

    uint8_t shadow_porta_{0u};
    uint8_t shadow_portb_{0u};
    uint8_t last_port_b_{0xFFu};

    core::health_state state_{core::health_state::health_failed};
    uint64_t last_ok_us_{0ULL};
    uint64_t last_check_us_{0ULL};
    uint32_t error_count_{0u};
    uint32_t drop_count_{0u};
    uint8_t consecutive_failures_{0u};
};

}  // namespace perabot::drivers
