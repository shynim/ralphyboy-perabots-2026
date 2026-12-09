// Task 4: calibration bench. Button 2 tap = next mode, button 1 tap = the mode's action, hold button 2 = end.
//   mode 0, maze look (Trial 2 step 2): LiDAR + sonars on, the robot standing still. The dashboard shows every LiDAR
//     point up to 3 m. Button 1: a 3 s report of each sonar (median echo vs the value expected in the "corridor
//     placement": axle centred between the side walls of a cell, facing along the corridor, the front wall one cell
//     ahead) and PERCEPT's LiDAR distances ahead / left / behind / right. The pose is set to the maze entry marker
//     facing +x, so a robot placed there lines up with the maze on the dashboard.
//   mode 1, colour trace (step 1a): LED index 2 off R off G off B off W, 0.5 s each; TELEM text "col ..." (settle
//     summary) and "cr ..." (readings every 20 ms).
//   mode 2, colour calibration and mode 3, colour test: see calib_colour.
#include "ctrl.h"

namespace perabot::app {

namespace {
constexpr uint8_t k_calib_modes = 4u;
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
    calib_col_busy_ = false;
    calib_col_ref_ = 0u;
    s_calib_led.store(0u);
    if (mode == 2u) {  // retake on top of the saved signatures
        if (!s_colour_refs_mbox.read(calib_refs_)) calib_refs_ = perception::colour_refs{};
        s_calib_led.store((40u << 16) | (40u << 8) | 40u);  // white: the floor first
    }
    const bool look = mode == 0u;
    s_lidar_on.store(look);
    s_sonar_on.store(look);
    s_look_on.store(look);
    constexpr const char* k_mode_text[k_calib_modes] = {
        "calib mode 0: maze look (tap 1 = report)", "calib mode 1: colour trace (tap 1 = trace)",
        "calib 2: colour calib, sensor on FLOOR, tap 1", "calib mode 3: colour test (LED = result)"};
    (void)s_ch_ctrl.push_text(t_.now_us, k_mode_text[mode < k_calib_modes ? mode : 0u]);
}

void ctrl_loop::calib_step(bool tapped1, bool tapped2, bool held) noexcept {
    const uint64_t now_us = t_.now_us;
    if (held) {
        s_calib_led.store(0u);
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
    if (calib_mode_ >= 2u) {
        calib_colour(tapped1);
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

namespace {
constexpr const char* k_ref_names[perception::k_tile_refs] = {"FLOOR", "BLUE tile", "GREEN tile", "RED"};
constexpr uint32_t k_led_dim = 40u;
// Index 0 while calibrating / testing: floor = white, blue, green, red; unknown = magenta.
uint32_t led_of(core::colour_class c) {
    switch (c) {
        case core::colour_class::colour_blue: return k_led_dim;
        case core::colour_class::colour_green: return k_led_dim << 8;
        case core::colour_class::colour_red: return k_led_dim << 16;
        case core::colour_class::colour_black: return (k_led_dim << 16) | (k_led_dim << 8) | k_led_dim;
        default: return (k_led_dim << 16) | k_led_dim;
    }
}
core::colour_class class_of(uint8_t ref) {
    return (ref == 1u) ? core::colour_class::colour_blue
         : (ref == 2u) ? core::colour_class::colour_green
         : (ref == 3u) ? core::colour_class::colour_red
                       : core::colour_class::colour_black;
}
}  // namespace

// Modes 2 (calibration) and 3 (live test), every tick.
//  2: tap 1 = take the surface under the sensor (3 reads, keep still) as the next one in floor -> blue -> green -> red
//     order (index 0 shows which: white / blue / green / red); each is saved to NVS at once, so one can be retaken by
//     tapping through. With all four: every pair's separation in % (LOW < tuning::colour_sep_low).
//  3: reads one after another; index 0 shows the result (white floor, blue, green, red, magenta unknown) + a TELEM
//     line each.
void ctrl_loop::calib_colour(bool tapped1) noexcept {
    const uint64_t now_us = t_.now_us;
    core::colour_sample cs{};
    const bool have = s_colour_mbox.read(cs);
    const bool fresh = have && cs.seq != calib_col_seq_;
    char line[80];
    if (calib_mode_ == 3u) {
        if (!calib_col_busy_) {
            calib_col_busy_ = true;
            calib_col_seq_ = have ? cs.seq : 0u;
            s_colour_read_req.fetch_add(1u);
            return;
        }
        if (!fresh) return;
        calib_col_seq_ = cs.seq;
        perception::colour_refs refs{};
        if (!s_colour_refs_mbox.read(refs)) refs = perception::colour_refs{};
        const perception::tile_result t = perception::classify_tile(cs, refs);
        s_calib_led.store(led_of(t.colour));
        // Distances to floor / blue / green and the margin in % of the brightest signature, then off/r/g/b.
        std::snprintf(line, sizeof(line), "T %s %d %d %d %d m%d %u/%u/%u/%u", tile_name(t.colour), pct(t.dist[0]),
                      pct(t.dist[1]), pct(t.dist[2]), pct(t.dist[3]), pct(t.margin), cs.raw_off, cs.raw_r, cs.raw_g,
                      cs.raw_b);
        (void)s_ch_ctrl.push_text(now_us, line);
        s_colour_read_req.fetch_add(1u);
        return;
    }
    if (calib_mode_ != 2u) return;
    if (tapped1 && !calib_col_busy_) {
        calib_col_busy_ = true;
        calib_col_n_ = 0u;
        for (float& v : calib_col_sum_) v = 0.0f;
        calib_col_seq_ = have ? cs.seq : 0u;
        s_colour_read_req.fetch_add(1u);
        std::snprintf(line, sizeof(line), "colour: taking %s, keep still", k_ref_names[calib_col_ref_]);
        (void)s_ch_ctrl.push_text(now_us, line);
        return;
    }
    if (!calib_col_busy_ || !fresh) return;
    calib_col_seq_ = cs.seq;
    if (cs.status != core::sample_status::ok) {
        calib_col_busy_ = false;
        post_led_event(led_event::refused);
        (void)s_ch_ctrl.push_text(now_us, "colour: ADC read failed, tap 1 again");
        return;
    }
    std::snprintf(line, sizeof(line), "cal %s #%u: %u/%u/%u/%u", k_ref_names[calib_col_ref_], calib_col_n_ + 1u,
                  cs.raw_off, cs.raw_r, cs.raw_g, cs.raw_b);
    (void)s_ch_ctrl.push_text(now_us, line);
    calib_col_sum_[0] += static_cast<float>(cs.raw_off);
    calib_col_sum_[1] += static_cast<float>(cs.raw_r);
    calib_col_sum_[2] += static_cast<float>(cs.raw_g);
    calib_col_sum_[3] += static_cast<float>(cs.raw_b);
    if (++calib_col_n_ < k_calib_col_reads) {
        s_colour_read_req.fetch_add(1u);
        return;
    }
    calib_col_busy_ = false;
    const float n = static_cast<float>(calib_col_n_);
    const float off = calib_col_sum_[0] / n;
    float* resp = calib_refs_.resp[calib_col_ref_];
    for (uint8_t k = 0u; k < 3u; ++k) resp[k] = std::fmax(calib_col_sum_[k + 1u] / n - off, 0.0f);
    calib_refs_.have = static_cast<uint8_t>(calib_refs_.have | (1u << calib_col_ref_));
    s_colour_refs_mbox.write(calib_refs_);
    s_colour_save_req.fetch_add(1u);
    post_led_event(led_event::confirm);
    std::snprintf(line, sizeof(line), "cal %s: off %d r %d g %d b %d", k_ref_names[calib_col_ref_],
                  static_cast<int>(std::lround(off)), static_cast<int>(std::lround(resp[0])),
                  static_cast<int>(std::lround(resp[1])), static_cast<int>(std::lround(resp[2])));
    (void)s_ch_ctrl.push_text(now_us, line);
    if (calib_refs_.have == perception::k_tile_refs_all) {  // every pair (F floor, B blue, G green, R red)
        constexpr char k_letter[perception::k_tile_refs] = {'F', 'B', 'G', 'R'};
        int len = std::snprintf(line, sizeof(line), "sep");
        bool low = false;
        for (uint8_t a = 0u; a < perception::k_tile_refs; ++a) {
            for (uint8_t b = static_cast<uint8_t>(a + 1u); b < perception::k_tile_refs; ++b) {
                const float d = perception::tile_ref_separation(calib_refs_, static_cast<perception::tile_ref>(a),
                                                                static_cast<perception::tile_ref>(b));
                low = low || d < tuning::colour_sep_low;
                if (len > 0 && len < static_cast<int>(sizeof(line))) {
                    len += std::snprintf(line + len, sizeof(line) - static_cast<size_t>(len), " %c%c %d", k_letter[a],
                                         k_letter[b], pct(d));
                }
            }
        }
        (void)s_ch_ctrl.push_text(now_us, line);
        (void)s_ch_ctrl.push_text(now_us, low ? "colour sep LOW (< 8): retake or shield the LDR" : "colour sep ok");
    }
    calib_col_ref_ = static_cast<uint8_t>((calib_col_ref_ + 1u) % perception::k_tile_refs);
    s_calib_led.store(led_of(class_of(calib_col_ref_)));
    std::snprintf(line, sizeof(line), "colour: next %s (tap 1)", k_ref_names[calib_col_ref_]);
    (void)s_ch_ctrl.push_text(now_us, line);
}

}  // namespace perabot::app
