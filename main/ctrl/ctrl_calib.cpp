// Calibration 1, the colour sensor. Picked with button 1 while idle, entered by holding button 2. Inside: button 2
// tap = next mode, button 1 tap = the mode's action, hold button 2 = end.
//   mode 1, colour trace: LED index 2 off R off G off B off W, 0.5 s each; TELEM text "col ..." (settle summary) and
//     "cr ..." (readings every 20 ms).
//   mode 2, colour calibration and mode 3, colour test: see calib_colour.
// Calibration 2, the line sensor (QTR-8RC): one sweep, see calib_line. Calibration 3, the arm: ctrl_servo.cpp.
#include "ctrl.h"

namespace perabot::app {

namespace {
constexpr uint8_t k_calib_modes = 3u;  // numbered 1..3
}  // namespace

void ctrl_loop::calib_start() noexcept {
    enter(bench_phase::calib, t_.now_us);
    if (calib_sel_ == 0u) calib_sel_ = 1u;  // hold without a pick = the first (colour)
    s_calib_sel.store(calib_sel_);
    if (calib_sel_ == 3u) {
        arm_start();
        return;
    }
    if (calib_sel_ == 2u) {  // straight into the sweep
        line_sweep_us_ = t_.now_us;
        line_sweep_n_ = 0u;
        perception::line_calib_reset(line_cal_);
        core::line_sample old{};
        line_seq_ = s_line_mbox.read(old) ? old.seq : 0u;  // only reads from now count
        s_line_mode.store(1u);  // emitters on, reads
        s_calib_led.store((40u << 16) | (30u << 8));  // index 1 amber while sweeping
        (void)s_ch_ctrl.push_text(t_.now_us, "line calib: sweep line + floor, tap 1 = stop");
        return;
    }
    (void)s_ch_ctrl.push_text(t_.now_us, "calib: tap 2 = mode, tap 1 = go, hold 2 = end");
    calib_mode(1u);
}

void ctrl_loop::calib_mode(uint8_t mode) noexcept {
    calib_mode_ = mode;
    calib_col_busy_ = false;
    calib_col_ref_ = 0u;
    s_calib_led.store(0u);
    if (mode == 2u) {  // retake on top of the saved signatures
        if (!s_colour_refs_mbox.read(calib_refs_)) calib_refs_ = perception::colour_refs{};
        s_calib_led.store((40u << 16) | (40u << 8) | 40u);  // white: the floor first
    }
    constexpr const char* k_mode_text[k_calib_modes] = {
        "calib mode 1: colour trace (tap 1 = trace)", "calib 2: colour calib, sensor on FLOOR, tap 1",
        "calib mode 3: colour test (LED = result)"};
    (void)s_ch_ctrl.push_text(t_.now_us, k_mode_text[(mode - 1u) % k_calib_modes]);
}

void ctrl_loop::calib_step(bool tapped1, bool tapped2, bool held, bool held1) noexcept {
    const uint64_t now_us = t_.now_us;
    if (held) {
        s_calib_led.store(0u);
        s_line_mode.store(0u);
        servo_release();
        post_led_event(led_event::calib_confirm);
        enter(bench_phase::waiting, now_us);
        (void)s_ch_ctrl.push_text(now_us, "calib ended");
        return;
    }
    if (calib_sel_ == 3u) {
        arm_step(tapped1, tapped2, held1);
        return;
    }
    if (calib_sel_ == 2u) {
        calib_line(tapped1);
        return;
    }
    if (tapped2) {
        calib_mode(static_cast<uint8_t>(calib_mode_ % k_calib_modes + 1u));
        return;
    }
    if (calib_mode_ >= 2u) {
        calib_colour(tapped1);
    } else if (tapped1) {
        s_colour_trace_req.fetch_add(1u);
        (void)s_ch_ctrl.push_text(now_us, "calib: colour trace (4 s)");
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
//     order (index 1 shows which: white / blue / green / red); each is saved to NVS at once, so one can be retaken by
//     tapping through. With all four: every pair's separation in % (LOW < tuning::colour_sep_low).
//  3: reads one after another; index 1 shows the result (white floor, blue, green, red, magenta unknown) + a TELEM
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
        post_led_event(led_event::calib_refused);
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
    post_led_event(led_event::calib_confirm);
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

// Line calibration (as QTRSensors calibrate()): from entry, every read widens each channel's min / max while every
// channel is swept over the line and the floor (by hand or turning the robot). Tap 1 or 10 s = stop: "mn" / "mx",
// saved to NVS if every range >= tuning::qtr_min_range_us (else "weak ch ..." and not saved), then back to idle.
void ctrl_loop::calib_line(bool tapped1) noexcept {
    const uint64_t now_us = t_.now_us;
    core::line_sample ls{};
    if (s_line_mbox.read(ls) && ls.seq != line_seq_) {
        line_seq_ = ls.seq;
        perception::line_calib_add(line_cal_, ls.raw_us);
        line_sweep_n_ += 1u;
    }
    if (tapped1 || now_us - line_sweep_us_ >= tuning::qtr_sweep_max_us) line_sweep_end();
}

void ctrl_loop::line_sweep_end() noexcept {
    const uint64_t now_us = t_.now_us;
    s_line_mode.store(0u);  // emitters off
    s_calib_led.store(0u);
    char line[64];  // values <= 2500: lines stay <= 42 chars
    const uint16_t* a = line_cal_.min_us;
    std::snprintf(line, sizeof(line), "mn %u %u %u %u %u %u %u %u", a[0], a[1], a[2], a[3], a[4], a[5], a[6], a[7]);
    (void)s_ch_ctrl.push_text(now_us, line);
    const uint16_t* b = line_cal_.max_us;
    std::snprintf(line, sizeof(line), "mx %u %u %u %u %u %u %u %u", b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]);
    (void)s_ch_ctrl.push_text(now_us, line);
    const uint8_t weak = perception::line_calib_weak(line_cal_);
    if (line_sweep_n_ == 0u) {
        post_led_event(led_event::calib_refused);
        (void)s_ch_ctrl.push_text(now_us, "line calib: no reads, NOT saved");
    } else if (weak != 0u) {
        int len = std::snprintf(line, sizeof(line), "line calib: weak ch");
        for (uint8_t i = 0u; i < perception::k_line_ch; ++i) {
            if ((weak & (1u << i)) != 0u && len > 0 && len < static_cast<int>(sizeof(line))) {
                len += std::snprintf(line + len, sizeof(line) - static_cast<size_t>(len), " %u", i + 1u);
            }
        }
        (void)s_ch_ctrl.push_text(now_us, line);
        (void)s_ch_ctrl.push_text(now_us, "line calib: NOT saved, hold 1 to retry");
        post_led_event(led_event::calib_refused);
    } else {
        s_line_cal_mbox.write(line_cal_);
        s_line_save_req.fetch_add(1u);
        post_led_event(led_event::calib_confirm);
        (void)s_ch_ctrl.push_text(now_us, "line calib ok");
    }
    enter(bench_phase::waiting, now_us);
}

}  // namespace perabot::app
