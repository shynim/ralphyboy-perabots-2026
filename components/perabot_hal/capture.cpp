#include "capture.h"

#if defined(ESP_PLATFORM)
#include "driver/gpio.h"
#include "driver/mcpwm_cap.h"
#include "esp_attr.h"
#include "esp_err.h"
#include "esp_timer.h"

namespace {

constexpr int k_mcpwm_groups = 2;
constexpr int k_max_ch_per_group = 3;

mcpwm_cap_timer_handle_t g_cap_timers[k_mcpwm_groups]{nullptr, nullptr};
int g_cap_chan_used[k_mcpwm_groups]{0, 0};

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
    if (edata->cap_edge == MCPWM_CAP_EDGE_POS) {
        self->inject_test_pulse(now, 0ULL, true);
    } else if (edata->cap_edge == MCPWM_CAP_EDGE_NEG) {
        self->inject_test_pulse(0ULL, now, false);
    }
    return false;
}

void IRAM_ATTR qtr_falling_edge_isr(void* arg) {
    auto* self = static_cast<perabot::hal::EspCaptureTimer*>(arg);
    if (self == nullptr) {
        return;
    }
    const uint64_t now = static_cast<uint64_t>(esp_timer_get_time());
    self->inject_test_fall(now);
}

}  // namespace
#endif

namespace perabot::hal {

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
    arm_time_us_ = arm_time_us;
    rise_us_ = 0ULL;
    fall_us_ = 0ULL;
    has_rise_ = false;
    has_fall_ = false;
    armed_ = initialized_;

#if defined(ESP_PLATFORM)
    if (initialized_ && !capture_mode_ && gpio_ >= 0) {
        gpio_intr_enable(static_cast<gpio_num_t>(gpio_));
    }
#endif
}

void EspCaptureTimer::disarm() {
    armed_ = false;
#if defined(ESP_PLATFORM)
    if (initialized_ && !capture_mode_ && gpio_ >= 0) {
        gpio_intr_disable(static_cast<gpio_num_t>(gpio_));
    }
#endif
}

bool EspCaptureTimer::poll_last_pulse(uint64_t& rise_us, uint64_t& fall_us, bool& is_high_now) {
    is_high_now = is_high_now_;
    if (!initialized_ || !has_rise_ || !has_fall_) {
        return false;
    }
    rise_us = rise_us_;
    fall_us = fall_us_;
    has_rise_ = false;
    has_fall_ = false;
    return true;
}

bool EspCaptureTimer::poll_fall_time(uint64_t& fall_us) {
    if (!initialized_ || !has_fall_) {
        return false;
    }
    fall_us = fall_us_;
    has_fall_ = false;
    return true;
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
