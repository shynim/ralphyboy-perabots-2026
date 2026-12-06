// Trial 1 v2 START fix: after the exit arc the robot spun once; PERCEPT kept the LiDAR points within 0.5 m (guess
// frame). wall_fix finds the left (x = 0) and bottom (y = 0) walls' face-on stretches and corrects the guess. The
// points are used for the fix only (no obstacles from them). Answers CTRL through s_loc_mbox.
#include <cmath>

#include "plan_internal.h"

namespace perabot::app {

void localise(uint64_t now_us, uint32_t seq) {
    char line[64];
    const uint32_t n = s_loc_n.load();
    core::pose p{};
    (void)s_hist.newest(p);  // the robot stands still after the spin (guess frame)
    perception::wall_fix_params prm{};
    const perception::wall_fix_result f = perception::fit_start_walls(s_loc_x, s_loc_y, n, p.x_m, p.y_m, prm);
    std::snprintf(line, sizeof(line), "fix %" PRIu32 " pts L %u/%dcm B %u/%dcm", n, f.n_left,
                  static_cast<int>(std::lround(f.span_left_m * 100.0f)), f.n_bottom,
                  static_cast<int>(std::lround(f.span_bottom_m * 100.0f)));
    (void)s_ch_plan.push_text(now_us, line);

    loc_result lr{};
    lr.seq = seq;
    float x = p.x_m;
    float y = p.y_m;
    float a = p.angle_rad;
    perception::apply_wall_fix(f, p.x_m, p.y_m, x, y, a);
    // The fixed pose must be where the exit arc can have taken the robot (well clear of the start walls).
    const bool plausible = x > 0.15f && x < 0.6f && y > 0.2f && y < 0.8f;
    if (f.ok && plausible) {
        lr.ok = true;
        lr.x_m = x;
        lr.y_m = y;
        lr.angle_rad = a;
        char ta[16];
        char tr[16];
        fmt_tenths(ta, sizeof(ta), static_cast<int32_t>(std::lround(a * core::k_rad_to_deg * 10.0f)));
        fmt_tenths(tr, sizeof(tr), static_cast<int32_t>(std::lround(f.rot_rad * core::k_rad_to_deg * 10.0f)));
        std::snprintf(line, sizeof(line), "FIX x %d y %d mm, %s deg", static_cast<int>(std::lround(x * 1000.0f)),
                      static_cast<int>(std::lround(y * 1000.0f)), ta);
        (void)s_ch_plan.push_text(now_us, line);
        std::snprintf(line, sizeof(line), "fix moved %+d %+d mm, %s deg", static_cast<int>(std::lround((x - p.x_m) * 1000.0f)),
                      static_cast<int>(std::lround((y - p.y_m) * 1000.0f)), tr);
        (void)s_ch_plan.push_text(now_us, line);
        std::snprintf(line, sizeof(line), "fix rms L %d B %d mm", static_cast<int>(std::lround(f.rms_left_m * 1000.0f)),
                      static_cast<int>(std::lround(f.rms_bottom_m * 1000.0f)));
        (void)s_ch_plan.push_text(now_us, line);
    } else {
        std::snprintf(line, sizeof(line), "NO FIX: %s", !f.ok ? "walls not seen well" : "fix out of place");
        (void)s_ch_plan.push_text(now_us, line);
    }
    s_start_fix.x_m = lr.ok ? x : p.x_m;
    s_start_fix.y_m = lr.ok ? y : p.y_m;
    s_start_fix.angle_rad = lr.ok ? a : p.angle_rad;
    s_have_fix = true;
    send_marks(now_us);
    s_loc_mbox.write(lr);
}
}  // namespace perabot::app
