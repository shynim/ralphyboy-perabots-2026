#pragma once

#include <cstdint>

namespace perabot::perception {

inline constexpr uint8_t k_line_ch = 8u;
inline constexpr float k_line_pos_max = 7000.0f;  // (k_line_ch - 1) * 1000, the QTRSensors scale

// Per-channel raw range from a calibration sweep (min = over white, max = over black). Saved to NVS as one blob.
struct line_calib {
    uint32_t magic;
    uint16_t version;
    uint32_t crc32;
    uint16_t min_us[k_line_ch];
    uint16_t max_us[k_line_ch];
};
inline constexpr uint32_t k_line_calib_magic = 0x31525451u;  // "QTR1"

void line_calib_reset(line_calib& c) noexcept;                               // min = max pulse, max = 0
void line_calib_add(line_calib& c, const uint16_t raw_us[k_line_ch]) noexcept;  // widen min / max
uint8_t line_calib_weak(const line_calib& c) noexcept;  // bit per channel whose range < tuning::qtr_min_range_us

// raw -> 0..1 (0 = white / calibrated min, 1 = black / max), clamped. A weak channel reads 0.
void line_normalise(const line_calib& c, const uint16_t raw_us[k_line_ch], float norm[k_line_ch]) noexcept;

// QTRSensors readLineBlack: weighted average 0..7000 (channel 1 = 0) over channels above the noise level; with the line
// lost, the end it was last seen nearest (0 or 7000).
class line_position {
public:
    float update(const float norm[k_line_ch], bool& on_line) noexcept;
    float last() const noexcept { return last_; }
    void reset() noexcept { last_ = k_line_pos_max * 0.5f; }

private:
    float last_{k_line_pos_max * 0.5f};
};

// Position -> lateral offset of the line from the panel centre, + = line to the robot's left (geometry::qtr_*).
float line_offset_m(float pos) noexcept;

}  // namespace perabot::perception
