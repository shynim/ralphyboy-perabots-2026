#include "line_position.h"

#include "geometry.h"
#include "tuning.h"

namespace perabot::perception {

namespace tuning = config::tuning;
namespace geometry = config::geometry;

void line_calib_reset(line_calib& c) noexcept {
    for (uint8_t i = 0u; i < k_line_ch; ++i) {
        c.min_us[i] = static_cast<uint16_t>(tuning::qtr_max_pulse_us);
        c.max_us[i] = 0u;
    }
}

void line_calib_add(line_calib& c, const uint16_t raw_us[k_line_ch]) noexcept {
    for (uint8_t i = 0u; i < k_line_ch; ++i) {
        if (raw_us[i] < c.min_us[i]) c.min_us[i] = raw_us[i];
        if (raw_us[i] > c.max_us[i]) c.max_us[i] = raw_us[i];
    }
}

uint8_t line_calib_weak(const line_calib& c) noexcept {
    uint8_t weak = 0u;
    for (uint8_t i = 0u; i < k_line_ch; ++i) {
        if (c.max_us[i] < c.min_us[i] || c.max_us[i] - c.min_us[i] < tuning::qtr_min_range_us) {
            weak = static_cast<uint8_t>(weak | (1u << i));
        }
    }
    return weak;
}

void line_normalise(const line_calib& c, const uint16_t raw_us[k_line_ch], float norm[k_line_ch]) noexcept {
    for (uint8_t i = 0u; i < k_line_ch; ++i) {
        norm[i] = 0.0f;
        if (c.max_us[i] <= c.min_us[i]) continue;
        const float v = (static_cast<float>(raw_us[i]) - static_cast<float>(c.min_us[i])) /
                        static_cast<float>(c.max_us[i] - c.min_us[i]);
        norm[i] = (v < 0.0f) ? 0.0f : (v > 1.0f) ? 1.0f : v;
    }
}

float line_position::update(const float norm[k_line_ch], bool& on_line) noexcept {
    on_line = false;
    float sum_w = 0.0f;
    float sum_wx = 0.0f;
    for (uint8_t i = 0u; i < k_line_ch; ++i) {
        const float v = norm[i];
        if (v >= tuning::qtr_on_line_frac) on_line = true;
        if (v > tuning::qtr_noise_frac) {
            sum_w += v;
            sum_wx += v * 1000.0f * static_cast<float>(i);
        }
    }
    if (!on_line) {  // lost: the end it went off (as the library)
        last_ = (last_ < k_line_pos_max * 0.5f) ? 0.0f : k_line_pos_max;
        return last_;
    }
    last_ = sum_wx / sum_w;
    return last_;
}

float line_offset_m(float pos) noexcept {
    const float right_of_centre_m = (pos / 1000.0f - 3.5f) * geometry::qtr_pitch_m;  // if channel 1 is on the left
    const float lateral_m = geometry::qtr_ch1_on_left ? -right_of_centre_m : right_of_centre_m;
    return lateral_m + geometry::qtr_lateral_offset_m;
}

}  // namespace perabot::perception
