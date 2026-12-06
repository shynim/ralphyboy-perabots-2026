// The START fix: corner_fit on the standing scan (LiDAR heading + position, or the sonars' position), else a guess
// on the last try; then plan_start_exit. Answers CTRL through s_loc_mbox / s_exit_mbox.
#include <cmath>
#include <cstring>

#include "plan_internal.h"

namespace perabot::app {

namespace {
// Median of the echoes a sonar gave while localising; NAN if it mostly heard nothing.
float sonar_median(uint8_t id) {
    float v[k_sonar_keep];
    uint8_t n = 0u;
    uint8_t pings = 0u;
    portENTER_CRITICAL(&s_sonar_mux);
    n = s_loc_sonar_echoes[id];
    pings = s_loc_sonar_pings[id];
    std::memcpy(v, s_loc_sonar_m[id], sizeof(v));
    portEXIT_CRITICAL(&s_sonar_mux);
    if (n > k_sonar_keep) n = static_cast<uint8_t>(k_sonar_keep);
    if (n < 3u || 2u * n < pings) return NAN;
    for (uint8_t i = 1u; i < n; ++i) {  // insertion sort, n <= 16
        const float x = v[i];
        uint8_t j = i;
        for (; j > 0u && v[j - 1u] > x; --j) v[j] = v[j - 1u];
        v[j] = x;
    }
    return v[n / 2u];
}
}  // namespace

// The START fix (corner_fit) and the way out of the corner; answers CTRL through the two mailboxes.
void localise(uint64_t now_us, uint32_t seq) {
    char line[64];
    const uint32_t n = s_loc_n.load();
    perception::corner_fit_params prm{};
    const perception::corner_fit_result r = perception::fit_start_corner(s_loc_x, s_loc_y, n, prm);
    float ranges[k_sonars];
    for (uint8_t i = 0u; i < k_sonars; ++i) ranges[i] = sonar_median(i);
    std::snprintf(line, sizeof(line), "fit: %" PRIu32 " pts, L%u/%u B%u/%u R%u T%u ru %d%%", n, r.n_left,
                  r.stretches_left, r.n_bottom, r.stretches_bottom, r.n_right, r.n_top,
                  static_cast<int>(std::lround(r.runner_up * 100.0f)));
    (void)s_ch_plan.push_text(now_us, line);
    std::snprintf(line, sizeof(line), "sonar mm F%d FL%d FR%d L%d R%d",
                  std::isfinite(ranges[0]) ? static_cast<int>(std::lround(ranges[0] * 1000.0f)) : -1,
                  std::isfinite(ranges[1]) ? static_cast<int>(std::lround(ranges[1] * 1000.0f)) : -1,
                  std::isfinite(ranges[2]) ? static_cast<int>(std::lround(ranges[2] * 1000.0f)) : -1,
                  std::isfinite(ranges[3]) ? static_cast<int>(std::lround(ranges[3] * 1000.0f)) : -1,
                  std::isfinite(ranges[4]) ? static_cast<int>(std::lround(ranges[4] * 1000.0f)) : -1);
    (void)s_ch_plan.push_text(now_us, line);

    loc_result lr{};
    lr.seq = seq;
    const char* why = nullptr;
    if (r.ok) {
        lr.ok = true;
        lr.x_m = r.x_m;
        lr.y_m = r.y_m;
        lr.angle_rad = r.angle_rad;
        // The sonars as a cross-check only (the LiDAR fit is the better one when the near walls echo).
        const perception::sonar_fix sf = perception::fit_start_sonars(r.angle_rad, ranges, prm);
        if (sf.ok) {
            std::snprintf(line, sizeof(line), "sonar check: %+d %+d mm vs lidar",
                          static_cast<int>(std::lround((sf.x_m - r.x_m) * 1000.0f)),
                          static_cast<int>(std::lround((sf.y_m - r.y_m) * 1000.0f)));
            (void)s_ch_plan.push_text(now_us, line);
        }
    } else if (!r.heading_ok) {
        why = "heading ambiguous (far walls not seen)";
    } else {
        // Black near walls: the LiDAR heading, the sonars' position.
        const perception::sonar_fix sf = perception::fit_start_sonars(r.angle_rad, ranges, prm);
        if (sf.ok) {
            lr.ok = true;
            lr.by_sonar = true;
            lr.x_m = sf.x_m;
            lr.y_m = sf.y_m;
            lr.angle_rad = r.angle_rad;
            std::snprintf(line, sizeof(line), "position by sonar: %u echoes, margin %d mm", sf.used,
                          static_cast<int>(std::lround(sf.margin_m * 1000.0f)));
            (void)s_ch_plan.push_text(now_us, line);
        } else {
            why = "near walls unseen, sonars ambiguous";
        }
    }
    if (!lr.ok && s_loc_last_try.load() && r.points > 0u) {
        // Last try: go on from the best guess (never just stand there). Heading: the best LiDAR heading. Position:
        // the sonars' best fit if any echo was used, else the middle of the START square.
        const perception::sonar_fix sf = perception::fit_start_sonars(r.angle_rad, ranges, prm);
        lr.ok = true;
        lr.by_sonar = true;
        lr.angle_rad = r.angle_rad;
        const bool sonar_in = sf.used > 0u && sf.x_m > 0.05f && sf.y_m > 0.05f && sf.x_m < prm.square_m &&
                              sf.y_m < prm.square_m;
        lr.x_m = sonar_in ? sf.x_m : 0.5f * prm.square_m;
        lr.y_m = sonar_in ? sf.y_m : 0.5f * prm.square_m;
        std::snprintf(line, sizeof(line), "GUESS start (%s): %s", sonar_in ? "sonar" : "centre", why);
        (void)s_ch_plan.push_text(now_us, line);
    }
    exit_msg em{};
    em.seq = seq;
    if (lr.ok) {
        core::pose p{};
        p.x_m = lr.x_m;
        p.y_m = lr.y_m;
        p.angle_rad = lr.angle_rad;
        em.way = planning::plan_start_exit(p);
        s_start_fix = p;
        s_have_fix = true;
        std::snprintf(line, sizeof(line), "START x %d y %d mm, %d deg (%s)",
                      static_cast<int>(std::lround(lr.x_m * 1000.0f)), static_cast<int>(std::lround(lr.y_m * 1000.0f)),
                      static_cast<int>(std::lround(lr.angle_rad * core::k_rad_to_deg)), lr.by_sonar ? "sonar" : "lidar");
        (void)s_ch_plan.push_text(now_us, line);
        if (em.way.ok) {
            std::snprintf(line, sizeof(line), "exit: %+d mm, turn %+d deg, %+d mm",
                          static_cast<int>(std::lround(em.way.first_m * 1000.0f)),
                          static_cast<int>(std::lround(em.way.turn_rad * core::k_rad_to_deg)),
                          static_cast<int>(std::lround(em.way.second_m * 1000.0f)));
            (void)s_ch_plan.push_text(now_us, line);
        }
        send_marks(now_us);
    } else {
        std::snprintf(line, sizeof(line), "NOT localised: %s", why);
        (void)s_ch_plan.push_text(now_us, line);
    }
    s_exit_mbox.write(em);
    s_loc_mbox.write(lr);
}
}  // namespace perabot::app
