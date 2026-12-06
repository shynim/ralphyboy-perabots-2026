// Tasks 4 / 5: sensor-trust calibration (see main/README.md). LiDAR and sonars on; button 2 hold = end, back to idle.
// While a recording runs PERCEPT streams every raw LiDAR point tagged with the recording number (record 15);
// SENSOR_IO's sonar records (type 6) and CTRL's path records (type 12: pose, yaw) run as always.
//   A (task 4, tools/lidar_trust.py): robot still, motors off; a tap = one k_calib_record_us recording.
//   B (task 5, tools/sonar_trust.py): robot in a room corner; a tap = k_calib_still_us still (the LiDAR finds the
//     walls), k_calib_spin_turns slow turns in place (sonar pings vs heading), k_calib_after_us still.
#include <cinttypes>
#include <cmath>

#include "ctrl.h"

namespace perabot::app {

void ctrl_loop::calib_start(uint8_t mode) noexcept {
    calib_mode_ = mode;
    s_calib_b.store(mode == 5u);
    s_lidar_on.store(true);
    s_sonar_on.store(true);
    s_calib_tag.store(0u);
    calib_until_us_ = 0ull;
    spin_step_ = 0u;
    enter(bench_phase::calib, t_.now_us);
    (void)s_ch_ctrl.push_text(t_.now_us, (mode == 5u) ? "calib B: tap = spin recording, hold = end"
                                                      : "calib A: tap = record 5 s, hold = end");
}

// End of a B recording, or abandoned: wheels stop, motor driver off.
void ctrl_loop::calib_stop(uint64_t now_us) noexcept {
    spin_step_ = 0u;
    spin_w_ = 0.0f;
    s_calib_tag.store(0u);
    s_motors.safe();
    motors_on(false);
    (void)now_us;
}

void ctrl_loop::calib_step(bool tapped, bool held) noexcept {
    const uint64_t now_us = t_.now_us;
    char line[48];
    // A: the recording's end.
    if (calib_until_us_ != 0ull && now_us >= calib_until_us_) {
        calib_until_us_ = 0ull;
        s_calib_tag.store(0u);
        std::snprintf(line, sizeof(line), "calib rec %u done", calib_n_);
        (void)s_ch_ctrl.push_text(now_us, line);
    }
    // B: still -> spin -> still.
    if (spin_step_ == 1u && now_us - spin_step_us_ >= k_calib_still_us) {
        spin_step_ = 2u;
        spin_step_us_ = now_us;
        spin_from_rad_ = turned_rad_;
        spin_w_ = 0.0f;
        fresh_wheels();
        std::snprintf(line, sizeof(line), "calib rec %u: spinning", calib_n_);
        (void)s_ch_ctrl.push_text(now_us, line);
    } else if (spin_step_ == 2u) {
        const float turned = turned_rad_ - spin_from_rad_;
        const bool done = turned >= k_calib_spin_turns * core::k_two_pi;
        if (done || now_us - spin_step_us_ > k_calib_spin_timeout_us) {
            spin_step_ = 3u;
            spin_step_us_ = now_us;
            spin_w_ = 0.0f;
            char a[16];
            fmt_tenths(a, sizeof(a), static_cast<int32_t>(std::lround(turned * core::k_rad_to_deg * 10.0f)));
            std::snprintf(line, sizeof(line), "calib rec %u: %s deg%s", calib_n_, a, done ? "" : " TIMEOUT");
            (void)s_ch_ctrl.push_text(now_us, line);
        }
    } else if (spin_step_ == 3u && now_us - spin_step_us_ >= k_calib_after_us) {
        calib_stop(now_us);
        std::snprintf(line, sizeof(line), "calib rec %u done", calib_n_);
        (void)s_ch_ctrl.push_text(now_us, line);
    }

    if (held) {
        calib_until_us_ = 0ull;
        calib_stop(now_us);
        s_lidar_on.store(false);
        s_sonar_on.store(false);
        enter(bench_phase::waiting, now_us);
        std::snprintf(line, sizeof(line), "calib ended after rec %u", calib_n_);
        (void)s_ch_ctrl.push_text(now_us, line);
        return;
    }
    if (!tapped) return;
    if (calib_until_us_ != 0ull || spin_step_ != 0u) {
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
    if (calib_mode_ == 5u) {
        spin_step_ = 1u;
        spin_step_us_ = now_us;
        motors_on(true);  // STBY now: the driver is up long before the spin starts
        std::snprintf(line, sizeof(line), "calib rec %u: still 3 s, then spin", calib_n_);
    } else {
        calib_until_us_ = now_us + k_calib_record_us;
        std::snprintf(line, sizeof(line), "calib rec %u: 5 s, hands off", calib_n_);
    }
    (void)s_ch_ctrl.push_text(now_us, line);
}

// Calib B spin: counter-clockwise in place at a ramped rate (wheel_pi holds the wheel speeds; the IMU counts the turn).
void ctrl_loop::calib_drive() noexcept {
    if (spin_step_ != 2u) return;
    spin_w_ = std::fmin(k_calib_spin_radps, spin_w_ + k_calib_spin_accel_radps2 * t_.dt_s);
    const float v = spin_w_ * geometry::wheel_track_m * 0.5f;
    t_.po.target.left_speed_mps = -v;
    t_.po.target.right_speed_mps = v;
    t_.running = true;
}

}  // namespace perabot::app
