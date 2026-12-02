#include "pcnt.h"

#if defined(ESP_PLATFORM)
#include "driver/pulse_cnt.h"
#include "esp_err.h"
#endif

namespace perabot::hal {

EspPcntCounter::~EspPcntCounter() {
#if defined(ESP_PLATFORM)
    if (chan_a_handle_ != nullptr) {
        pcnt_del_channel(static_cast<pcnt_channel_handle_t>(chan_a_handle_));
        chan_a_handle_ = nullptr;
    }
    if (chan_b_handle_ != nullptr) {
        pcnt_del_channel(static_cast<pcnt_channel_handle_t>(chan_b_handle_));
        chan_b_handle_ = nullptr;
    }
    if (unit_handle_ != nullptr) {
        pcnt_unit_disable(static_cast<pcnt_unit_handle_t>(unit_handle_));
        pcnt_del_unit(static_cast<pcnt_unit_handle_t>(unit_handle_));
        unit_handle_ = nullptr;
    }
#endif
    initialized_ = false;
}

bool EspPcntCounter::init(int unit_id, int pin_a, int pin_b, uint32_t glitch_filter_ns) {
    initialized_ = false;
    accum_count_ = 0;
    if (unit_id < 0 || pin_a < 0 || pin_b < 0) {
        return false;
    }
    unit_id_ = unit_id;

#if defined(ESP_PLATFORM)
    pcnt_unit_config_t unit_cfg{};
    unit_cfg.low_limit = -32768;
    unit_cfg.high_limit = 32767;
    unit_cfg.intr_priority = 0;
    unit_cfg.flags.accum_count = 1;

    pcnt_unit_handle_t unit = nullptr;
    if (pcnt_new_unit(&unit_cfg, &unit) != ESP_OK || unit == nullptr) {
        return false;
    }

    if (glitch_filter_ns > 0U) {
        pcnt_glitch_filter_config_t filter_cfg{};
        filter_cfg.max_glitch_ns = glitch_filter_ns;
        if (pcnt_unit_set_glitch_filter(unit, &filter_cfg) != ESP_OK) {
            pcnt_del_unit(unit);
            return false;
        }
    }

    pcnt_chan_config_t ch_a_cfg{};
    ch_a_cfg.edge_gpio_num = pin_a;
    ch_a_cfg.level_gpio_num = pin_b;
    ch_a_cfg.flags.virt_edge_io_num = 0;
    ch_a_cfg.flags.virt_level_io_num = 0;
    ch_a_cfg.flags.io_loop_back = 0;
    ch_a_cfg.flags.invert_edge_input = 0;
    ch_a_cfg.flags.invert_level_input = 0;

    pcnt_channel_handle_t ch_a = nullptr;
    if (pcnt_new_channel(unit, &ch_a_cfg, &ch_a) != ESP_OK || ch_a == nullptr) {
        pcnt_del_unit(unit);
        return false;
    }

    pcnt_chan_config_t ch_b_cfg{};
    ch_b_cfg.edge_gpio_num = pin_b;
    ch_b_cfg.level_gpio_num = pin_a;
    ch_b_cfg.flags.virt_edge_io_num = 0;
    ch_b_cfg.flags.virt_level_io_num = 0;
    ch_b_cfg.flags.io_loop_back = 0;
    ch_b_cfg.flags.invert_edge_input = 0;
    ch_b_cfg.flags.invert_level_input = 0;

    pcnt_channel_handle_t ch_b = nullptr;
    if (pcnt_new_channel(unit, &ch_b_cfg, &ch_b) != ESP_OK || ch_b == nullptr) {
        pcnt_del_channel(ch_a);
        pcnt_del_unit(unit);
        return false;
    }

    pcnt_channel_set_edge_action(ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    pcnt_channel_set_level_action(ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);
    pcnt_channel_set_edge_action(ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE);
    pcnt_channel_set_level_action(ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE);

    pcnt_unit_add_watch_point(unit, -32768);
    pcnt_unit_add_watch_point(unit, 32767);

    if (pcnt_unit_enable(unit) != ESP_OK || pcnt_unit_clear_count(unit) != ESP_OK ||
        pcnt_unit_start(unit) != ESP_OK) {
        pcnt_del_channel(ch_b);
        pcnt_del_channel(ch_a);
        pcnt_del_unit(unit);
        return false;
    }

    unit_handle_ = static_cast<void*>(unit);
    chan_a_handle_ = static_cast<void*>(ch_a);
    chan_b_handle_ = static_cast<void*>(ch_b);
#else
    (void)pin_a;
    (void)pin_b;
    (void)glitch_filter_ns;
#endif

    initialized_ = true;
    return true;
}

int64_t EspPcntCounter::read_accumulated_count() {
    if (!initialized_) {
        return 0;
    }
#if defined(ESP_PLATFORM)
    auto* unit = static_cast<pcnt_unit_handle_t>(unit_handle_);
    if (unit == nullptr) {
        return 0;
    }
    int val = 0;
    if (pcnt_unit_get_count(unit, &val) == ESP_OK) {
        accum_count_ = static_cast<int64_t>(val);
    }
#endif
    return accum_count_;
}

void EspPcntCounter::reset() {
    accum_count_ = 0;
#if defined(ESP_PLATFORM)
    if (initialized_ && unit_handle_ != nullptr) {
        auto* unit = static_cast<pcnt_unit_handle_t>(unit_handle_);
        pcnt_unit_clear_count(unit);
    }
#endif
}

void EspPcntCounter::set_test_count(int64_t count) {
    accum_count_ = count;
}

}  // namespace perabot::hal
