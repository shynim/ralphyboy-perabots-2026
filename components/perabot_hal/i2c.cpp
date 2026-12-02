#include "i2c.h"

#include <cstring>

#if defined(ESP_PLATFORM)
#include "driver/i2c_master.h"
#include "esp_err.h"
#endif

namespace perabot::hal {

EspI2cBus::~EspI2cBus() {
#if defined(ESP_PLATFORM)
    if (bus_handle_ != nullptr) {
        i2c_del_master_bus(static_cast<i2c_master_bus_handle_t>(bus_handle_));
        bus_handle_ = nullptr;
    }
#endif
    initialized_ = false;
}

bool EspI2cBus::init(
    int port_num, int sda_pin, int scl_pin, uint32_t freq_hz, uint32_t timeout_ms) {
    initialized_ = false;
    if (port_num < 0 || sda_pin < 0 || scl_pin < 0 || freq_hz == 0U || timeout_ms == 0U) {
        return false;
    }

    port_num_ = port_num;
    sda_pin_ = sda_pin;
    scl_pin_ = scl_pin;
    freq_hz_ = freq_hz;
    timeout_ms_ = timeout_ms;

#if defined(ESP_PLATFORM)
    if (bus_handle_ != nullptr) {
        i2c_del_master_bus(static_cast<i2c_master_bus_handle_t>(bus_handle_));
        bus_handle_ = nullptr;
    }

    i2c_master_bus_config_t bus_cfg{};
    bus_cfg.i2c_port = port_num_;
    bus_cfg.sda_io_num = static_cast<gpio_num_t>(sda_pin_);
    bus_cfg.scl_io_num = static_cast<gpio_num_t>(scl_pin_);
    bus_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    bus_cfg.glitch_ignore_cnt = 7;
    bus_cfg.intr_priority = 0;
    bus_cfg.trans_queue_depth = 0;
    bus_cfg.flags.enable_internal_pullup = false;  // External 4.7k pull-ups to 3.3V per pin map

    i2c_master_bus_handle_t handle = nullptr;
    if (i2c_new_master_bus(&bus_cfg, &handle) != ESP_OK || handle == nullptr) {
        return false;
    }
    bus_handle_ = static_cast<void*>(handle);
#endif

    initialized_ = true;
    return true;
}

bool EspI2cBus::write_reg(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) {
    if (!initialized_ || (len > 0 && data == nullptr) || len > 64U) {
        return false;
    }

#if defined(ESP_PLATFORM)
    auto* bus = static_cast<i2c_master_bus_handle_t>(bus_handle_);
    if (bus == nullptr) {
        return false;
    }

    i2c_device_config_t dev_cfg{};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = addr;
    dev_cfg.scl_speed_hz = freq_hz_;

    i2c_master_dev_handle_t dev = nullptr;
    if (i2c_master_bus_add_device(bus, &dev_cfg, &dev) != ESP_OK || dev == nullptr) {
        return false;
    }

    uint8_t tx_buf[65]{};
    tx_buf[0] = reg;
    if (len > 0) {
        std::memcpy(&tx_buf[1], data, len);
    }

    const esp_err_t err = i2c_master_transmit(dev, tx_buf, len + 1U, static_cast<int>(timeout_ms_));
    i2c_master_bus_rm_device(dev);
    return (err == ESP_OK);
#else
    (void)addr;
    (void)reg;
    (void)data;
    return true;
#endif
}

bool EspI2cBus::read_reg(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) {
    if (!initialized_ || data == nullptr || len == 0 || len > 64U) {
        return false;
    }

#if defined(ESP_PLATFORM)
    auto* bus = static_cast<i2c_master_bus_handle_t>(bus_handle_);
    if (bus == nullptr) {
        return false;
    }

    i2c_device_config_t dev_cfg{};
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = addr;
    dev_cfg.scl_speed_hz = freq_hz_;

    i2c_master_dev_handle_t dev = nullptr;
    if (i2c_master_bus_add_device(bus, &dev_cfg, &dev) != ESP_OK || dev == nullptr) {
        return false;
    }

    const esp_err_t err = i2c_master_transmit_receive(
        dev, &reg, 1U, data, len, static_cast<int>(timeout_ms_));
    i2c_master_bus_rm_device(dev);
    return (err == ESP_OK);
#else
    (void)addr;
    (void)reg;
    return true;
#endif
}

bool EspI2cBus::recover_bus() {
#if defined(ESP_PLATFORM)
    auto* bus = static_cast<i2c_master_bus_handle_t>(bus_handle_);
    if (bus != nullptr) {
        if (i2c_master_bus_reset(bus) == ESP_OK) {
            initialized_ = true;
            return true;
        }
    }
#endif
    return init(port_num_, sda_pin_, scl_pin_, freq_hz_, timeout_ms_);
}

}  // namespace perabot::hal
