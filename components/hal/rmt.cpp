#include "rmt.h"

#if defined(ESP_PLATFORM)
#include "driver/rmt_tx.h"
#include "esp_err.h"
#endif

namespace perabot::hal {

EspRmtPixels::~EspRmtPixels() {
#if defined(ESP_PLATFORM)
    if (encoder_handle_ != nullptr) {
        rmt_del_encoder(static_cast<rmt_encoder_handle_t>(encoder_handle_));
        encoder_handle_ = nullptr;
    }
    if (chan_handle_ != nullptr) {
        rmt_disable(static_cast<rmt_channel_handle_t>(chan_handle_));
        rmt_del_channel(static_cast<rmt_channel_handle_t>(chan_handle_));
        chan_handle_ = nullptr;
    }
#endif
    initialized_ = false;
}

bool EspRmtPixels::init(int gpio, size_t num_leds) {
    initialized_ = false;
    num_leds_ = 0U;
    gpio_ = gpio;
    for (size_t i = 0; i < 8U; ++i) {
        cache_[i] = rgb8{0U, 0U, 0U};
    }

    if (gpio_ < 0 || num_leds == 0U || num_leds > 8U) {
        return false;
    }

#if defined(ESP_PLATFORM)
    rmt_tx_channel_config_t tx_cfg{};
    tx_cfg.gpio_num = static_cast<gpio_num_t>(gpio_);
    tx_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
    tx_cfg.resolution_hz = 10000000U;  // 10 MHz -> 100 ns tick
    tx_cfg.mem_block_symbols = 64U;
    tx_cfg.trans_queue_depth = 2U;
    tx_cfg.flags.invert_out = 0U;
    tx_cfg.flags.with_dma = 0U;

    rmt_channel_handle_t tx_chan = nullptr;
    if (rmt_new_tx_channel(&tx_cfg, &tx_chan) != ESP_OK || tx_chan == nullptr) {
        return false;
    }

    rmt_bytes_encoder_config_t bytes_cfg{};
    bytes_cfg.bit0.level0 = 1U;
    bytes_cfg.bit0.duration0 = 4U;   // ~0.4 us high
    bytes_cfg.bit0.level1 = 0U;
    bytes_cfg.bit0.duration1 = 8U;   // ~0.8 us low
    bytes_cfg.bit1.level0 = 1U;
    bytes_cfg.bit1.duration0 = 8U;   // ~0.8 us high
    bytes_cfg.bit1.level1 = 0U;
    bytes_cfg.bit1.duration1 = 4U;   // ~0.4 us low
    bytes_cfg.flags.msb_first = 1U;

    rmt_encoder_handle_t enc = nullptr;
    if (rmt_new_bytes_encoder(&bytes_cfg, &enc) != ESP_OK || enc == nullptr) {
        rmt_del_channel(tx_chan);
        return false;
    }

    if (rmt_enable(tx_chan) != ESP_OK) {
        rmt_del_encoder(enc);
        rmt_del_channel(tx_chan);
        return false;
    }

    chan_handle_ = static_cast<void*>(tx_chan);
    encoder_handle_ = static_cast<void*>(enc);
#endif

    num_leds_ = num_leds;
    initialized_ = true;
    return true;
}

bool EspRmtPixels::write_pixels(const rgb8* pixels, size_t count) {
    if (!initialized_ || pixels == nullptr || count == 0U || count > num_leds_) {
        return false;
    }

    for (size_t i = 0; i < count; ++i) {
        cache_[i] = pixels[i];
    }

#if defined(ESP_PLATFORM)
    uint8_t grb[24]{};
    for (size_t i = 0; i < count; ++i) {
        grb[i * 3U + 0U] = pixels[i].g;
        grb[i * 3U + 1U] = pixels[i].r;
        grb[i * 3U + 2U] = pixels[i].b;
    }

    rmt_transmit_config_t tcfg{};
    tcfg.loop_count = 0;
    const esp_err_t err = rmt_transmit(
        static_cast<rmt_channel_handle_t>(chan_handle_),
        static_cast<rmt_encoder_handle_t>(encoder_handle_),
        grb,
        count * 3U,
        &tcfg);
    if (err != ESP_OK) {
        return false;
    }
    (void)rmt_tx_wait_all_done(static_cast<rmt_channel_handle_t>(chan_handle_), 5);
#endif

    return true;
}

rgb8 EspRmtPixels::last_pixel(size_t idx) const {
    if (idx >= num_leds_) {
        return rgb8{0U, 0U, 0U};
    }
    return cache_[idx];
}

}  // namespace perabot::hal
