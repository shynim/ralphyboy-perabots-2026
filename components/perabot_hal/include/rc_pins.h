#pragma once

#include <cstdint>

namespace perabot::hal {

// QTR-8RC style RC pins: drive every pin high together (charges the sensor caps), then release them all at once
// (inputs, no pulls) so each discharges through its phototransistor. The fall times come from edge_timer.
class rc_pins {
public:
    virtual ~rc_pins() = default;
    virtual bool init(const int* gpios, uint8_t count) = 0;
    // Charges for charge_us (busy wait), releases, returns the release time (us).
    virtual uint64_t charge_and_release(uint32_t charge_us) = 0;
};

class EspRcPins final : public rc_pins {
public:
    bool init(const int* gpios, uint8_t count) override;
    uint64_t charge_and_release(uint32_t charge_us) override;

    void set_test_release_us(uint64_t t_us) noexcept { test_release_us_ = t_us; }  // host tests only

private:
    uint32_t mask_lo_ = 0u;  // GPIO 0..31
    uint32_t mask_hi_ = 0u;  // GPIO 32..48
    bool initialized_ = false;
    uint64_t test_release_us_ = 0ULL;
};

}  // namespace perabot::hal
