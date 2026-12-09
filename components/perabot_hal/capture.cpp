#include "capture.h"

#if defined(ESP_PLATFORM)
#include "driver/gpio.h"
#include "driver/mcpwm_cap.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#define PB_CAP_IRAM IRAM_ATTR

namespace {

constexpr int k_mcpwm_groups = 2;
constexpr int k_max_ch_per_group = 3;

mcpwm_cap_timer_handle_t g_cap_timers[k_mcpwm_groups]{nullptr, nullptr};
int g_cap_chan_used[k_mcpwm_groups]{0, 0};

// Guards the edge state shared by the capture ISR and SENSOR_IO: 64-bit fields tear on this 32-bit CPU.
portMUX_TYPE g_cap_mux = portMUX_INITIALIZER_UNLOCKED;

bool ensure_cap_timer(int group_id, mcpwm_cap_timer_handle_t* out_timer) {
    if (group_id < 0 || group_id >= k_mcpwm_groups || out_timer == nullptr) {
        return false;
    }
    if (g_cap_timers[group_id] == nullptr) {
        mcpwm_capture_timer_config_t tcfg{};
        tcfg.group_id = group_id;
        tcfg.clk_src = MCPWM_CAPTURE_CLK_SRC_DEFAULT;
        tcfg.resolution_hz = 1000000U;  // 1 MHz -> 1 us ticks
        mcpwm_cap_timer_handle_t timer = nullptr;
        if (mcpwm_new_capture_timer(&tcfg, &timer) != ESP_OK || timer == nullptr) {
            return false;
        }
        if (mcpwm_capture_timer_enable(timer) != ESP_OK ||
            mcpwm_capture_timer_start(timer) != ESP_OK) {
            mcpwm_del_capture_timer(timer);
            return false;
        }
        g_cap_timers[group_id] = timer;
    }
    *out_timer = g_cap_timers[group_id];
    return true;
}

bool IRAM_ATTR mcpwm_echo_cap_cb(
    mcpwm_cap_channel_handle_t cap_chan,
    const mcpwm_capture_event_data_t* edata,
    void* user_data) {
    (void)cap_chan;
    auto* self = static_cast<perabot::hal::EspCaptureTimer*>(user_data);
    if (self == nullptr || edata == nullptr) {
        return false;
    }
    const uint64_t now = static_cast<uint64_t>(esp_timer_get_time());
    self->on_hw_edge(edata->cap_edge == MCPWM_CAP_EDGE_POS, edata->cap_value, now);
    return false;
}

void IRAM_ATTR qtr_falling_edge_isr(void* arg) {
    auto* self = static_cast<perabot::hal::EspCaptureTimer*>(arg);
    if (self == nullptr) {
        return;
    }
    self->on_edge_fall(static_cast<uint64_t>(esp_timer_get_time()));
}

}  // namespace
#define PB_CAP_LOCK() portENTER_CRITICAL(&g_cap_mux)
#define PB_CAP_UNLOCK() portEXIT_CRITICAL(&g_cap_mux)
#define PB_CAP_LOCK_ISR() portENTER_CRITICAL_ISR(&g_cap_mux)
#define PB_CAP_UNLOCK_ISR() portEXIT_CRITICAL_ISR(&g_cap_mux)
#else
#define PB_CAP_IRAM
#define PB_CAP_LOCK()
#define PB_CAP_UNLOCK()
#define PB_CAP_LOCK_ISR()
#define PB_CAP_UNLOCK_ISR()
#endif

namespace perabot::hal {

void EspCaptureTimer::set_resolution(uint32_t hz) noexcept {
    if (hz == 0u) {
        return;
    }
    res_hz_ = hz;
    us_per_tick_q32_ = ((1000000ull << 32) + hz / 2u) / hz;
    max_width_ticks_ = hz / 10u;
}

void EspCaptureTimer::set_test_resolution_hz(uint32_t hz) noexcept { set_resolution(hz); }

// ISR context: integer maths only, no flash-resident calls (MCPWM ISR is cache-safe).
PB_CAP_IRAM void EspCaptureTimer::on_hw_edge(bool rising, uint32_t ticks, uint64_t isr_us) noexcept {
    PB_CAP_LOCK_ISR();
    if (armed_) {
        if (rising) {
            rise_ticks_ = ticks;
            rise_us_ = isr_us;
            has_rise_ = true;
            has_fall_ = false;
        } else if (has_rise_) {
            // Unsigned subtraction survives the 32-bit timer wrapping (every ~53 s at 80 MHz).
            uint32_t width_ticks = ticks - rise_ticks_;
            if (width_ticks > max_width_ticks_) {
                width_ticks = max_width_ticks_;  // far beyond any echo; the driver rejects it anyway
            }
            fall_us_ = rise_us_ + ((static_cast<uint64_t>(width_ticks) * us_per_tick_q32_ + (1ull << 31)) >> 32);
            has_fall_ = true;
        }
    }
    is_high_now_ = rising;
    PB_CAP_UNLOCK_ISR();
}

// GPIO ISR (QTR edge mode): the first fall after arm() counts; later ones (noise) are ignored.
PB_CAP_IRAM void EspCaptureTimer::on_edge_fall(uint64_t isr_us) noexcept {
    PB_CAP_LOCK_ISR();
    if (armed_ && !has_fall_ && isr_us >= arm_time_us_) {
        fall_us_ = isr_us;
        has_fall_ = true;
    }
    PB_CAP_UNLOCK_ISR();
}

EspCaptureTimer::~EspCaptureTimer() {
    disarm();
#if defined(ESP_PLATFORM)
    if (cap_chan_handle_ != nullptr) {
        mcpwm_del_capture_channel(static_cast<mcpwm_cap_channel_handle_t>(cap_chan_handle_));
        cap_chan_handle_ = nullptr;
    }
#endif
    initialized_ = false;
}

bool EspCaptureTimer::init_capture(int group_or_ch, int gpio, bool isr_safe) {
    (void)group_or_ch;
    (void)isr_safe;
    initialized_ = false;
    armed_ = false;
    capture_mode_ = true;
    gpio_ = gpio;
    if (gpio_ < 0) {
        return false;
    }

#if defined(ESP_PLATFORM)
    int target_group = -1;
    for (int g = 0; g < k_mcpwm_groups; ++g) {
        if (g_cap_chan_used[g] < k_max_ch_per_group) {
            target_group = g;
            break;
        }
    }

    mcpwm_cap_timer_handle_t cap_timer = nullptr;
    if (target_group >= 0 && ensure_cap_timer(target_group, &cap_timer)) {
        // The S3 may ignore the requested 1 MHz and run at APB (80 MHz): use what the driver reports.
        uint32_t res_hz = 0u;
        if (mcpwm_capture_timer_get_resolution(cap_timer, &res_hz) == ESP_OK && res_hz > 0u) {
            set_resolution(res_hz);
        }
        mcpwm_capture_channel_config_t ccfg{};
        ccfg.gpio_num = gpio_;
        ccfg.prescale = 1U;
        ccfg.flags.pos_edge = 1U;
        ccfg.flags.neg_edge = 1U;

        mcpwm_cap_channel_handle_t chan = nullptr;
        if (mcpwm_new_capture_channel(cap_timer, &ccfg, &chan) == ESP_OK && chan != nullptr) {
            mcpwm_capture_event_callbacks_t cbs{};
            cbs.on_cap = mcpwm_echo_cap_cb;
            if (mcpwm_capture_channel_register_event_callbacks(chan, &cbs, this) == ESP_OK &&
                mcpwm_capture_channel_enable(chan) == ESP_OK) {
                cap_chan_handle_ = static_cast<void*>(chan);
                g_cap_chan_used[target_group] += 1;
                initialized_ = true;
                return true;
            }
            mcpwm_del_capture_channel(chan);
        }
    }

    // Fallback to GPIO edge IRQ if hardware MCPWM capture channels are full.
    return init_edge_irq(gpio_, isr_safe);
#else
    initialized_ = true;
    return true;
#endif
}

bool EspCaptureTimer::init_edge_irq(int gpio, bool isr_safe) {
    (void)isr_safe;
    initialized_ = false;
    armed_ = false;
    capture_mode_ = false;
    gpio_ = gpio;
    if (gpio_ < 0) {
        return false;
    }

#if defined(ESP_PLATFORM)
    static bool isr_service_installed = false;
    if (!isr_service_installed) {
        int flags = 0;
#if defined(CONFIG_GPIO_CTRL_FUNC_IN_IRAM)
        flags |= ESP_INTR_FLAG_IRAM;
#endif
        if (gpio_install_isr_service(flags) != ESP_OK &&
            gpio_install_isr_service(flags) != ESP_ERR_INVALID_STATE) {
            return false;
        }
        isr_service_installed = true;
    }

    gpio_num_t g = static_cast<gpio_num_t>(gpio_);
    gpio_set_intr_type(g, GPIO_INTR_NEGEDGE);
    if (gpio_isr_handler_add(g, qtr_falling_edge_isr, this) != ESP_OK) {
        return false;
    }
    gpio_intr_disable(g);
#endif

    initialized_ = true;
    return true;
}

void EspCaptureTimer::arm(uint64_t arm_time_us) {
    PB_CAP_LOCK();
    arm_time_us_ = arm_time_us;
    rise_us_ = 0ULL;
    fall_us_ = 0ULL;
    rise_ticks_ = 0u;
    has_rise_ = false;
    has_fall_ = false;
    armed_ = initialized_;
    PB_CAP_UNLOCK();

#if defined(ESP_PLATFORM)
    if (initialized_ && !capture_mode_ && gpio_ >= 0) {
        gpio_intr_enable(static_cast<gpio_num_t>(gpio_));
    }
#endif
}

void EspCaptureTimer::disarm() {
    PB_CAP_LOCK();
    armed_ = false;
    PB_CAP_UNLOCK();
#if defined(ESP_PLATFORM)
    if (initialized_ && !capture_mode_ && gpio_ >= 0) {
        gpio_intr_disable(static_cast<gpio_num_t>(gpio_));
    }
#endif
}

bool EspCaptureTimer::poll_last_pulse(uint64_t& rise_us, uint64_t& fall_us, bool& is_high_now) {
    bool got = false;
    PB_CAP_LOCK();
    is_high_now = is_high_now_;
    if (initialized_ && has_rise_ && has_fall_) {
        rise_us = rise_us_;
        fall_us = fall_us_;
        has_rise_ = false;
        has_fall_ = false;
        got = true;
    }
    PB_CAP_UNLOCK();
    return got;
}

bool EspCaptureTimer::poll_fall_time(uint64_t& fall_us) {
    bool got = false;
    PB_CAP_LOCK();
    if (initialized_ && has_fall_) {
        fall_us = fall_us_;
        has_fall_ = false;
        got = true;
    }
    PB_CAP_UNLOCK();
    return got;
}

void EspCaptureTimer::inject_test_pulse(uint64_t rise_us, uint64_t fall_us, bool is_high_now) {
    if (!armed_) {
        is_high_now_ = is_high_now;
        return;
    }
    if (rise_us > 0ULL) {
        rise_us_ = rise_us;
        has_rise_ = true;
    }
    if (fall_us > 0ULL) {
        fall_us_ = fall_us;
        has_fall_ = true;
    }
    is_high_now_ = is_high_now;
}

void EspCaptureTimer::inject_test_fall(uint64_t fall_us) {
    if (!armed_) {
        return;
    }
    if (fall_us >= arm_time_us_) {
        fall_us_ = fall_us;
        has_fall_ = true;
    }
}

}  // namespace perabot::hal
