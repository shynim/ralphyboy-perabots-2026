#include "adc.h"

#if defined(ESP_PLATFORM)
#include "esp_adc/adc_oneshot.h"
#include "esp_err.h"
#endif

namespace perabot::hal {

EspAdcChannel::~EspAdcChannel() {
#if defined(ESP_PLATFORM)
    if (oneshot_handle_ != nullptr) {
        adc_oneshot_del_unit(static_cast<adc_oneshot_unit_handle_t>(oneshot_handle_));
        oneshot_handle_ = nullptr;
    }
#endif
    initialized_ = false;
}

bool EspAdcChannel::init(int unit_id, int channel, int gpio) {
    initialized_ = false;
    if (unit_id != 1 || channel < 0 || channel > 9 || gpio < 0) {
        return false;
    }

    unit_id_ = unit_id;
    channel_ = channel;
    gpio_ = gpio;

#if defined(ESP_PLATFORM)
    if (oneshot_handle_ != nullptr) {
        adc_oneshot_del_unit(static_cast<adc_oneshot_unit_handle_t>(oneshot_handle_));
        oneshot_handle_ = nullptr;
    }

    adc_oneshot_unit_init_cfg_t unit_cfg{};
    unit_cfg.unit_id = ADC_UNIT_1;
    unit_cfg.ulp_mode = ADC_ULP_MODE_DISABLE;

    adc_oneshot_unit_handle_t handle = nullptr;
    if (adc_oneshot_new_unit(&unit_cfg, &handle) != ESP_OK || handle == nullptr) {
        return false;
    }

    adc_oneshot_chan_cfg_t chan_cfg{};
    chan_cfg.bitwidth = ADC_BITWIDTH_DEFAULT;
    chan_cfg.atten = ADC_ATTEN_DB_12;

    if (adc_oneshot_config_channel(handle, static_cast<adc_channel_t>(channel_), &chan_cfg) != ESP_OK) {
        adc_oneshot_del_unit(handle);
        return false;
    }
    oneshot_handle_ = static_cast<void*>(handle);
#endif

    initialized_ = true;
    return true;
}

bool EspAdcChannel::read_raw(uint16_t& raw_out) {
    raw_out = 0U;
    if (!initialized_) {
        return false;
    }

#if defined(ESP_PLATFORM)
    auto* handle = static_cast<adc_oneshot_unit_handle_t>(oneshot_handle_);
    if (handle == nullptr) {
        return false;
    }
    int raw_val = 0;
    if (adc_oneshot_read(handle, static_cast<adc_channel_t>(channel_), &raw_val) != ESP_OK || raw_val < 0) {
        return false;
    }
    raw_out = static_cast<uint16_t>(raw_val);
    return true;
#else
    raw_out = 2048U;
    return true;
#endif
}

bool EspAdcChannel::read_volts(float& volts_out) {
    volts_out = 0.0f;
    uint16_t raw = 0U;
    if (!read_raw(raw)) {
        return false;
    }
    // 12-bit scale reference (~3.3V full scale at 12 dB attenuation)
    volts_out = (static_cast<float>(raw) / 4095.0f) * 3.3f;
    return true;
}

}  // namespace perabot::hal
