#pragma once

#include <cstdint>

namespace perabot::hal {

class AnalogIn {
public:
    virtual ~AnalogIn() = default;
    virtual bool init(int unit_id, int channel, int gpio) = 0;
    virtual bool read_raw(uint16_t& raw_out) = 0;
    virtual bool read_volts(float& volts_out) = 0;
};

class EspAdcChannel final : public AnalogIn {
public:
    EspAdcChannel() = default;
    ~EspAdcChannel() override;

    EspAdcChannel(const EspAdcChannel&) = delete;
    EspAdcChannel& operator=(const EspAdcChannel&) = delete;

    bool init(int unit_id, int channel, int gpio) override;
    bool read_raw(uint16_t& raw_out) override;
    bool read_volts(float& volts_out) override;

private:
    bool initialized_ = false;
    int unit_id_ = 1;
    int channel_ = 0;
    int gpio_ = -1;
    void* oneshot_handle_ = nullptr;
};

}  // namespace perabot::hal
