// Task 4: sensor-trust calibration (see main/README.md). The robot stands still, motors off; LiDAR and sonars on.
// Button 2 tap = one recording of k_calib_record_us: PERCEPT streams every raw LiDAR point tagged with the recording
// number (record 15), SENSOR_IO's sonar records (type 6) run as always. Hold = end, back to idle.
// tools/lidar_trust.py matches the recordings to the placements by number.
#include <cinttypes>

#include "ctrl.h"

namespace perabot::app {

void ctrl_loop::calib_start() noexcept {
    s_lidar_on.store(true);
    s_sonar_on.store(true);
    s_calib_tag.store(0u);
    calib_until_us_ = 0ull;
    enter(bench_phase::calib, t_.now_us);
    (void)s_ch_ctrl.push_text(t_.now_us, "calib: tap = record 5 s, hold = end");
}

void ctrl_loop::calib_step(bool tapped, bool held) noexcept {
    const uint64_t now_us = t_.now_us;
    char line[48];
    if (calib_until_us_ != 0ull && now_us >= calib_until_us_) {
        calib_until_us_ = 0ull;
        s_calib_tag.store(0u);
        std::snprintf(line, sizeof(line), "calib rec %u done", calib_n_);
        (void)s_ch_ctrl.push_text(now_us, line);
    }
    if (held) {
        calib_until_us_ = 0ull;
        s_calib_tag.store(0u);
        s_lidar_on.store(false);
        s_sonar_on.store(false);
        enter(bench_phase::waiting, now_us);
        std::snprintf(line, sizeof(line), "calib ended after rec %u", calib_n_);
        (void)s_ch_ctrl.push_text(now_us, line);
        return;
    }
    if (!tapped) return;
    if (calib_until_us_ != 0ull) {
        (void)s_ch_ctrl.push_text(now_us, "calib: still recording, tap ignored");
        return;
    }
    if (!lidar_rpm_ok()) {
        post_led_event(led_event::refused);
        char a[16];
        fmt_tenths(a, sizeof(a), static_cast<int32_t>(s_lidar_rpm_x10.load()));
        std::snprintf(line, sizeof(line), "calib: LiDAR rpm %s not in band", a);
        (void)s_ch_ctrl.push_text(now_us, line);
        return;
    }
    calib_n_ = static_cast<uint8_t>((calib_n_ == 255u) ? 1u : calib_n_ + 1u);
    s_calib_tag.store(calib_n_);
    calib_until_us_ = now_us + k_calib_record_us;
    std::snprintf(line, sizeof(line), "calib rec %u: 5 s, hands off", calib_n_);
    (void)s_ch_ctrl.push_text(now_us, line);
}

}  // namespace perabot::app
