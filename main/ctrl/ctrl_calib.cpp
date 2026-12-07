// Task 4: calibration bench. Button 2 tap = next mode, button 1 tap = the mode's action, hold button 2 = end.
//   mode 0, maze look (Trial 2 step 2): LiDAR + sonars on, the robot standing still. The dashboard shows every LiDAR
//     point up to 3 m. Button 1: a 3 s report of each sonar (median echo vs the value expected in the "corridor
//     placement": axle centred between the side walls of a cell, facing along the corridor, the front wall one cell
//     ahead) and PERCEPT's LiDAR distances ahead / left / behind / right. The pose is set to the maze entry marker
//     facing +x, so a robot placed there lines up with the maze on the dashboard.
//   mode 1, colour trace (step 1a, parked until the colour papers arrive): LED index 2 off R off G off B off W, 0.5 s
//     each; TELEM text "col ..." (settle summary) and "cr ..." (readings every 20 ms).
#include "ctrl.h"

namespace perabot::app {

namespace {
constexpr uint8_t k_calib_modes = 2u;
constexpr uint64_t k_sonar_report_us = 3000000ull;
constexpr const char* k_names[k_sonars] = {"F", "FL", "FR", "L", "R"};
// Corridor placement, robot frame (axle centre): side walls at +-half the clear width, front wall one cell ahead.
constexpr float k_side_m = geometry::maze_clear_width_m * 0.5f;
constexpr float k_front_m = geometry::maze_cell_pitch_m + geometry::maze_clear_width_m * 0.5f;
constexpr float k_hear_rad = 0.80f;  // 46 deg: count a wall at 45 deg off the axis too (FL)

// The echo expected: the perpendicular distance to the nearest wall whose normal is within the sonar's cone.
float expected_m(uint8_t id) {
    const auto& sp = geometry::sonar_poses[id];
    const float normal[3] = {0.0f, core::k_half_pi, -core::k_half_pi};
    const float dist[3] = {k_front_m - sp.x_m, k_side_m - sp.y_m, k_side_m + sp.y_m};
    float best = NAN;
    for (int w = 0; w < 3; ++w) {
        if (std::fabs(core::wrap_angle_rad(sp.yaw_rad - normal[w])) > k_hear_rad) continue;
        if (!(dist[w] >= best)) best = dist[w];
    }
    return best;
}
}  // namespace

void ctrl_loop::calib_start() noexcept {
    // Pose: on the maze entry marker facing +x (where Trial 1 ends).
    core::pose g{};
    g.x_m = geometry::trial1_goal_x_m;
    g.y_m = geometry::trial1_goal_y_m;
    g.angle_rad = 0.0f;
    s_est.init(g, geometry::wheel_track_m, g.angle_rad - imu_.yaw_rad, 0.0f);
    s_hist.clear();
    enter(bench_phase::calib, t_.now_us);
    (void)s_ch_ctrl.push_text(t_.now_us, "calib: tap 2 = mode, tap 1 = go, hold 2 = end");
    calib_mode(0u);
}

void ctrl_loop::calib_mode(uint8_t mode) noexcept {
    calib_mode_ = mode;
    calib_sonar_until_us_ = 0ull;
    const bool look = mode == 0u;
    s_lidar_on.store(look);
    s_sonar_on.store(look);
    s_look_on.store(look);
    (void)s_ch_ctrl.push_text(t_.now_us, look ? "calib mode 0: maze look (tap 1 = report)"
                                              : "calib mode 1: colour trace (tap 1 = trace)");
}

void ctrl_loop::calib_step(bool tapped1, bool tapped2, bool held) noexcept {
    const uint64_t now_us = t_.now_us;
    if (held) {
        s_look_on.store(false);
        s_lidar_on.store(false);
        s_sonar_on.store(false);
        post_led_event(led_event::confirm);
        enter(bench_phase::waiting, now_us);
        (void)s_ch_ctrl.push_text(now_us, "calib ended");
        return;
    }
    if (tapped2) {
        calib_mode(static_cast<uint8_t>((calib_mode_ + 1u) % k_calib_modes));
        return;
    }
    if (tapped1 && calib_mode_ == 1u) {
        s_colour_trace_req.fetch_add(1u);
        (void)s_ch_ctrl.push_text(now_us, "calib: colour trace (4 s)");
    } else if (tapped1 && calib_mode_ == 0u && calib_sonar_until_us_ == 0ull) {
        calib_sonar_until_us_ = now_us + k_sonar_report_us;
        for (uint8_t id = 0u; id < k_sonars; ++id) {
            calib_sonar_n_[id] = 0u;
            calib_sonar_miss_[id] = 0u;
            calib_sonar_ms_[id] = s_sonar_ms[id].load();
        }
        s_look_report_req.fetch_add(1u);
        (void)s_ch_ctrl.push_text(now_us, "calib: report in 3 s, keep still");
    }
    if (calib_sonar_until_us_ == 0ull) return;
    for (uint8_t id = 0u; id < k_sonars; ++id) {  // every new ping
        const uint32_t ms = s_sonar_ms[id].load();
        if (ms == calib_sonar_ms_[id]) continue;
        calib_sonar_ms_[id] = ms;
        const uint32_t mm = s_sonar_mm[id].load();
        if (mm == 0u) {
            if (calib_sonar_miss_[id] < 255u) ++calib_sonar_miss_[id];
        } else if (calib_sonar_n_[id] < k_calib_keep) {
            calib_sonar_mm_[id][calib_sonar_n_[id]++] = static_cast<uint16_t>(mm);
        }
    }
    if (now_us >= calib_sonar_until_us_) sonar_report();
}

// Each sonar: median echo, spread, misses, and the corridor-placement value with the difference.
void ctrl_loop::sonar_report() noexcept {
    const uint64_t now_us = t_.now_us;
    calib_sonar_until_us_ = 0ull;
    char line[80];
    for (uint8_t id = 0u; id < k_sonars; ++id) {
        uint16_t* v = calib_sonar_mm_[id];
        const uint8_t n = calib_sonar_n_[id];
        for (uint8_t i = 1u; i < n; ++i) {  // insertion sort for the median
            const uint16_t x = v[i];
            uint8_t j = i;
            for (; j > 0u && v[j - 1u] > x; --j) v[j] = v[j - 1u];
            v[j] = x;
        }
        const float exp_m = expected_m(id);
        const int exp_mm = std::isfinite(exp_m) ? static_cast<int>(std::lround(exp_m * 1000.0f)) : -1;
        if (n == 0u) {
            std::snprintf(line, sizeof(line), "son %s none (miss %u) exp %d", k_names[id],
                          calib_sonar_miss_[id], exp_mm);
        } else {
            const int med = v[n / 2u];
            std::snprintf(line, sizeof(line), "son %s %d (%u-%u) n%u m%u exp %d d%+d", k_names[id], med,
                          v[0], v[n - 1u], n, calib_sonar_miss_[id], exp_mm, exp_mm < 0 ? 0 : med - exp_mm);
        }
        (void)s_ch_ctrl.push_text(now_us, line);
    }
}

}  // namespace perabot::app
