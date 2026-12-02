#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::hal {

class register_bus {
public:
    virtual ~register_bus() = default;
    virtual bool init(int port_num, int sda_pin, int scl_pin, uint32_t freq_hz, uint32_t timeout_ms) = 0;
    virtual bool write_reg(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) = 0;
    virtual bool read_reg(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) = 0;
    virtual bool recover_bus() = 0;
};

class EspI2cBus final : public register_bus {
public:
    EspI2cBus() = default;
    ~EspI2cBus() override;

    EspI2cBus(const EspI2cBus&) = delete;
    EspI2cBus& operator=(const EspI2cBus&) = delete;

    bool init(int port_num, int sda_pin, int scl_pin, uint32_t freq_hz, uint32_t timeout_ms) override;
    bool write_reg(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) override;
    bool read_reg(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) override;
    bool recover_bus() override;

private:
    bool initialized_ = false;
    int port_num_ = 0;
    int sda_pin_ = -1;
    int scl_pin_ = -1;
    uint32_t freq_hz_ = 400000U;
    uint32_t timeout_ms_ = 3U;
    void* bus_handle_ = nullptr;
};

}  // namespace perabot::hal
