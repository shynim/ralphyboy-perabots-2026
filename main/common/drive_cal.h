#pragma once
// Drive calibration that the dashboard can redo on the day (10 Dec): wheel sizes, track, wheel_pi feedforward and
// gains. Defaults = geometry.h / tuning.h; TELEM loads the NVS blob "drive_cal" at boot (both builds), the dashboard
// sets / saves it (debug build, Configure tab ids 240-247), CTRL applies it while idle.
#include <cstddef>
#include <cstdint>

namespace perabot::app {

struct drive_cal {
    uint32_t magic;
    uint16_t version;
    uint16_t reserved0;
    float wheel_d_left_m;
    float wheel_d_right_m;
    float track_m;
    float ff_ks;
    float ff_kv;
    float ff_ka;
    float pi_kp;
    float pi_ki;
    uint32_t crc32;  // over everything before it
};
inline constexpr uint32_t k_drive_cal_magic = 0x31564444u;  // "DDV1"
inline constexpr size_t k_drive_params = 8u;

struct drive_param_def {
    uint16_t id;   // Robot-Dashboard params.json wire id (never reused)
    float min;
    float max;
};
extern const drive_param_def k_drive_param_defs[k_drive_params];

drive_cal drive_cal_defaults() noexcept;
float* drive_param(drive_cal& c, size_t i) noexcept;          // the i-th value (k_drive_param_defs order)
int drive_param_index(uint16_t id) noexcept;                  // -1 = not a drive parameter
uint32_t drive_cal_crc(const drive_cal& c) noexcept;          // of the values only
void drive_cal_seal(drive_cal& c) noexcept;                   // magic, version, crc32
bool drive_cal_valid(const drive_cal& c) noexcept;            // magic, crc and every value in range

}  // namespace perabot::app
