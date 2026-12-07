// Task 2: Trial 2 (maze clues). Step 4 (7 Dec): cell moves. The robot starts on the maze entry marker facing +x
// (where Trial 1 ends). LiDAR + sonars on; PERCEPT locks onto the maze walls (heading + grid), CTRL turns the pose by
// the lock, then PERCEPT votes every edge wall / open and sends CTRL its view (maze_view) every 100 ms.
// Button 2 tap = go / stop: the robot drives cell centre to cell centre by the left-hand rule (a test route that
// needs no layout: the explorer comes in step 5), out of the exit or for k_maze_max_cells. While driving, L / R / F
// echoes off known walls correct the pose (centring = L and R both at the distance their measured wall lines give;
// F = the front-wall reset, only when it agrees with a known wall within 4 cm). Each arrival prints
// "cell c,r H lat L fwd F nN": the last side residual (mm, + = the robot was left of its pose), the last front
// residual (mm, + = the wall was further than the pose said) and the corrections of the leg.
// Button 1 tap = report (PERCEPT: lines and an ASCII maze). Hold button 2 = end. LED green.
#include "ctrl.h"

namespace perabot::app {

namespace {
constexpr char k_heading_names[4] = {'E', 'N', 'W', 'S'};

float axis_rad(uint8_t h) { return static_cast<float>(h) * core::k_half_pi; }

void step_cell(int c, int r, uint8_t h, int& nc, int& nr) {
    nc = c + ((h == 0u) ? 1 : (h == 2u) ? -1 : 0);
    nr = r + ((h == 1u) ? 1 : (h == 3u) ? -1 : 0);
}

bool in_maze(int c, int r) { return c >= 0 && c < maze_view::k_cols && r >= 0 && r < maze_view::k_rows; }

bool is_exit_edge(int c, int r, uint8_t h) {
    return c == geometry::maze_exit_col && r == geometry::maze_exit_row && h == 0u;
}
}  // namespace

void ctrl_loop::maze_start() noexcept {
    core::pose g{};
    g.x_m = geometry::trial1_goal_x_m;
    g.y_m = geometry::trial1_goal_y_m;
    g.angle_rad = 0.0f;
    s_est.init(g, geometry::wheel_track_m, g.angle_rad - imu_.yaw_rad, 0.0f);
    s_hist.clear();
    prev_yaw_rad_ = g.angle_rad;
    localised_ = true;  // pose records to the dashboard
    by_sonar_ = false;
    maze_lock_seen_ = s_maze_applied.load();
    maze_locked_us_ = 0ull;
    maze_go_ = false;
    maze_leaving_ = false;
    maze_c_ = -1;
    maze_r_ = static_cast<int8_t>(geometry::maze_entry_row);
    maze_h_ = 0u;
    maze_cells_ = 0u;
    maze_wait_us_ = 0ull;
    mv_ = maze_view{};
    const maze_view* old_view = nullptr;  // a view left from an earlier task 2 run is void
    (void)s_maze_views.acquire_read(old_view);
    maze_view_floor_ = (old_view != nullptr) ? old_view->seq : 0u;
    s_lidar_on.store(true);
    s_sonar_on.store(true);
    s_maze_lock_req.fetch_add(1u);
    s_maze_on.store(true);
    enter(bench_phase::maze, t_.now_us);
    (void)s_ch_ctrl.push_text(t_.now_us, "task 2: tap 2 go/stop, tap 1 report");
}

void ctrl_loop::maze_end(const char* why) noexcept {
    s_maze_on.store(false);
    s_lidar_on.store(false);
    s_sonar_on.store(false);
    motors_on(false);
    maze_go_ = false;
    localised_ = false;
    enter(bench_phase::waiting, t_.now_us);
    (void)s_ch_ctrl.push_text(t_.now_us, why);
}

void ctrl_loop::maze_step(bool tapped1, bool tapped2, bool held) noexcept {
    const uint64_t now_us = t_.now_us;
    if (held) {
        post_led_event(led_event::confirm);
        maze_end("task 2 ended");
        return;
    }
    if (tapped1) s_maze_report_req.fetch_add(1u);
    maze_take_lock();
    const maze_view* v = nullptr;
    if (s_maze_views.acquire_read(v) && v != nullptr && v->seq > maze_view_floor_ && v->seq != mv_.seq) mv_ = *v;

    if (tapped2) {
        if (maze_go_) {
            maze_go_ = false;
            enter(bench_phase::maze, now_us);  // the move stops (no moving phase)
            (void)s_ch_ctrl.push_text(now_us, "maze: stopped (tap 2 = go on)");
        } else if (maze_locked_us_ == 0ull) {
            (void)s_ch_ctrl.push_text(now_us, "maze: no lock yet");
        } else if (maze_c_ >= maze_view::k_cols) {
            (void)s_ch_ctrl.push_text(now_us, "maze: already out (hold 2 = end)");
        } else {
            maze_go_ = true;
            maze_wait_us_ = 0ull;
            if (maze_cells_ == 0u) maze_t0_us_ = now_us;
            motors_on(true);
            (void)s_ch_ctrl.push_text(now_us, "maze: go");
        }
    }
    if (ph_ == bench_phase::maze_drive) maze_sonar_fixes();
    if (ph_ == bench_phase::maze && maze_go_ && maze_locked_us_ != 0ull && mv_.seq != 0u &&
        now_us - maze_locked_us_ >= k_maze_settle_us) {
        maze_decide();
    }
}

// A new lock from PERCEPT: turn the pose about the pivot (the robot's own position: it stands still).
void ctrl_loop::maze_take_lock() noexcept {
    maze_lock_msg m{};
    if (!s_maze_lock_mbox.read(m) || m.seq == 0u || m.seq == maze_lock_seen_) return;
    maze_lock_seen_ = m.seq;
    if (m.ok) {
        const core::pose& cur = t_.pose;
        const float c = std::cos(m.rot_rad);
        const float s = std::sin(m.rot_rad);
        const float dx = cur.x_m - m.pivot_x_m;
        const float dy = cur.y_m - m.pivot_y_m;
        core::pose p{};
        p.x_m = m.pivot_x_m + c * dx - s * dy;
        p.y_m = m.pivot_y_m + s * dx + c * dy;
        p.angle_rad = core::wrap_angle_rad(cur.angle_rad + m.rot_rad);
        s_est.init(p, geometry::wheel_track_m, p.angle_rad - imu_.yaw_rad, 0.0f);
        s_hist.clear();
        prev_yaw_rad_ = p.angle_rad;
    }
    maze_locked_us_ = t_.now_us;
    maze_view_floor_ = (mv_.seq > maze_view_floor_) ? mv_.seq : maze_view_floor_;  // views of the old frame are void
    mv_ = maze_view{};
    s_maze_applied.store(m.seq);
}

// At a cell centre (or the entry marker): left, straight, right, else back. An unknown edge before the choice is
// waited for (k_maze_wait_unknown_us), then taken as closed. Never back out of the entry; the exit edge leads out.
void ctrl_loop::maze_decide() noexcept {
    const uint64_t now_us = t_.now_us;
    if (maze_c_ < 0) {  // entry marker -> the entry cell
        maze_nh_ = 0u;
        maze_drive_to(0, maze_r_);
        return;
    }
    if (maze_cells_ >= k_maze_max_cells) {
        maze_go_ = false;
        (void)s_ch_ctrl.push_text(now_us, "maze: cell limit, stopped");
        return;
    }
    const uint8_t order[3] = {static_cast<uint8_t>((maze_h_ + 1u) % 4u), maze_h_,
                              static_cast<uint8_t>((maze_h_ + 3u) % 4u)};
    int pick = -1;
    for (uint8_t i = 0u; i < 3u && pick < 0; ++i) {
        const uint8_t h = order[i];
        int nc = 0, nr = 0;
        step_cell(maze_c_, maze_r_, h, nc, nr);
        const bool exit = is_exit_edge(maze_c_, maze_r_, h);
        if (!in_maze(nc, nr) && !exit) continue;  // boundary (the entry too)
        const uint8_t e = mv_.edge(maze_c_, maze_r_, h);
        if (e == 1u || (exit && e != 2u)) {
            pick = h;
        } else if (e == 0u) {
            if (maze_wait_us_ == 0ull) maze_wait_us_ = now_us;
            if (now_us - maze_wait_us_ < k_maze_wait_unknown_us) return;  // wait for the votes
        }
    }
    if (pick < 0) {  // dead end: back the way it came (open by definition), unless that is the entry
        const uint8_t back = static_cast<uint8_t>((maze_h_ + 2u) % 4u);
        int nc = 0, nr = 0;
        step_cell(maze_c_, maze_r_, back, nc, nr);
        if (!in_maze(nc, nr)) {
            maze_go_ = false;
            (void)s_ch_ctrl.push_text(now_us, "maze: nowhere to go, stopped");
            return;
        }
        pick = back;
    }
    if (maze_wait_us_ != 0ull) {
        char line[48];
        std::snprintf(line, sizeof(line), "maze: waited %u ms for edges",
                      static_cast<unsigned>((now_us - maze_wait_us_) / 1000ull));
        (void)s_ch_ctrl.push_text(now_us, line);
    }
    maze_wait_us_ = 0ull;
    maze_nh_ = static_cast<uint8_t>(pick);
    maze_leaving_ = is_exit_edge(maze_c_, maze_r_, maze_nh_);
    int nc = 0, nr = 0;
    step_cell(maze_c_, maze_r_, maze_nh_, nc, nr);
    const float target = axis_rad(maze_nh_);
    if (std::fabs(core::wrap_angle_rad(target - t_.pose.angle_rad)) > k_maze_fix_axis_tol_rad) {
        maze_nc_ = static_cast<int8_t>(nc);
        maze_nr_ = static_cast<int8_t>(nr);
        fresh_wheels();
        s_prim.start_turn_to(t_.pose, target, k_turn_radps, now_us, k_move_timeout_us);
        enter(bench_phase::maze_turn, now_us);
    } else {
        maze_drive_to(nc, nr);
    }
}

// A straight leg from the current cell's centre (the corridor's centreline; the entry marker: the pose) to the next.
void ctrl_loop::maze_drive_to(int c, int r) noexcept {
    const uint64_t now_us = t_.now_us;
    maze_nc_ = static_cast<int8_t>(c);
    maze_nr_ = static_cast<int8_t>(r);
    if (!(maze_c_ >= 0 && mv_.centre(maze_c_, maze_r_, maze_px_[0], maze_py_[0]))) {
        maze_px_[0] = t_.pose.x_m;
        maze_py_[0] = t_.pose.y_m;
    }
    if (maze_leaving_) {  // out through the exit: past the exit cell's centre
        maze_px_[1] = maze_px_[0] + k_maze_exit_out_m;
        maze_py_[1] = maze_py_[0];
    } else if (!mv_.centre(c, r, maze_px_[1], maze_py_[1])) {
        maze_go_ = false;
        enter(bench_phase::maze, now_us);
        (void)s_ch_ctrl.push_text(now_us, "maze: no centre for the next cell");
        return;
    }
    maze_lat_mm_ = 0;
    maze_fwd_mm_ = 0;
    maze_fixes_ = 0u;
    for (uint8_t id = 0u; id < k_sonars; ++id) maze_ping_ms_[id] = s_sonar_ms[id].load();  // new pings only
    fresh_wheels();
    s_prim.start_follow_path(maze_px_, maze_py_, 2u, k_maze_mps, now_us, k_move_timeout_us);
    enter(bench_phase::maze_drive, now_us);
}

void ctrl_loop::maze_move_done(bool ok) noexcept {
    const uint64_t now_us = t_.now_us;
    if (!ok) {
        maze_go_ = false;
        enter(bench_phase::maze, now_us);
        (void)s_ch_ctrl.push_text(now_us, "maze: move timed out (tap 2 = go on)");
        return;
    }
    if (ph_ == bench_phase::maze_turn) {
        maze_drive_to(maze_nc_, maze_nr_);
        return;
    }
    char line[48];
    if (maze_leaving_) {
        maze_leaving_ = false;
        maze_go_ = false;
        maze_c_ = static_cast<int8_t>(maze_view::k_cols);  // outside, past the exit
        enter(bench_phase::maze, now_us);
        std::snprintf(line, sizeof(line), "maze: out, %u cells, %u s", maze_cells_,
                      static_cast<unsigned>((now_us - maze_t0_us_) / 1000000ull));
        (void)s_ch_ctrl.push_text(now_us, line);
        return;
    }
    maze_c_ = maze_nc_;
    maze_r_ = maze_nr_;
    maze_h_ = maze_nh_;
    ++maze_cells_;
    std::snprintf(line, sizeof(line), "cell %d,%d %c lat %+d fwd %+d n%u", maze_c_, maze_r_,
                  k_heading_names[maze_h_], maze_lat_mm_, maze_fwd_mm_, maze_fixes_);
    (void)s_ch_ctrl.push_text(now_us, line);
    enter(bench_phase::maze, now_us);  // next tick: decide
}

// Every new L / R / F echo while driving straight: a pose fix against the known wall it should be hearing.
void ctrl_loop::maze_sonar_fixes() noexcept {
    if (std::fabs(t_.pose.turn_rate_radps) > k_maze_fix_max_turn_radps || mv_.seq == 0u) return;
    constexpr uint8_t k_ids[3] = {0u, 3u, 4u};  // F, L, R (FL / FR hear wall ends and corners)
    for (const uint8_t id : k_ids) {
        const uint32_t ms = s_sonar_ms[id].load();
        if (ms == maze_ping_ms_[id]) continue;
        maze_ping_ms_[id] = ms;
        const uint32_t mm = s_sonar_mm[id].load();
        if (mm == 0u || s_sonar_streak[id].load() < 2u) continue;
        float res = 0.0f;
        const float range = static_cast<float>(mm) * 0.001f + tuning::maze_sonar_bias_m;
        if (!maze_sonar_fix(id, range, (id == 0u) ? 2 : 0, res)) continue;
        const int16_t res_mm = static_cast<int16_t>(std::lround(res * 1000.0f));
        if (id == 0u) {
            maze_fwd_mm_ = res_mm;
        } else {
            // L further than expected = the robot was right of its pose; R further = left. + = left.
            maze_lat_mm_ = (id == 3u) ? static_cast<int16_t>(-res_mm) : res_mm;
        }
    }
}

// Sonar `id` heard range_m: walk from the sensor's cell along its axis through up to max_cells open edges to the
// first wall; if the echo is within the gate of that wall's measured face, move the pose by a fraction of the
// difference along the axis. res_m = echo - expected.
bool ctrl_loop::maze_sonar_fix(uint8_t id, float range_m, int max_cells, float& res_m) noexcept {
    const core::pose& p = t_.pose;
    const auto& sp = geometry::sonar_poses[id];
    const float c = std::cos(p.angle_rad);
    const float s = std::sin(p.angle_rad);
    const float sx = p.x_m + c * sp.x_m - s * sp.y_m;
    const float sy = p.y_m + s * sp.x_m + c * sp.y_m;
    const float a = p.angle_rad + sp.yaw_rad;
    const int q = static_cast<int>(std::lround(a / core::k_half_pi));
    if (std::fabs(core::wrap_angle_rad(a - static_cast<float>(q) * core::k_half_pi)) > k_maze_fix_axis_tol_rad) {
        return false;
    }
    const uint8_t d = static_cast<uint8_t>(((q % 4) + 4) % 4);
    int cc = 0, rr = 0;
    if (!mv_.cell_of(sx, sy, cc, rr)) return false;
    bool wall = false;
    for (int k = 0; k <= max_cells; ++k) {
        const uint8_t e = mv_.edge(cc, rr, d);
        if (e == 2u) {
            wall = true;
            break;
        }
        if (e != 1u) return false;
        int nc = 0, nr = 0;
        step_cell(cc, rr, d, nc, nr);
        if (!in_maze(nc, nr)) return false;
        cc = nc;
        rr = nr;
    }
    if (!wall) return false;
    // On the middle of the edge only (wall ends and posts give other echoes).
    const bool ew = (d == 0u || d == 2u);
    const float f = ew ? (sy - mv_.ly_m[rr]) / (mv_.ly_m[rr + 1] - mv_.ly_m[rr])
                       : (sx - mv_.lx_m[cc]) / (mv_.lx_m[cc + 1] - mv_.lx_m[cc]);
    if (f < 0.2f || f > 0.8f) return false;
    const float half_t = 0.5f * geometry::maze_wall_thick_m;
    // The face of that very segment (its own measured position: segments of one line differ by cm).
    const float wall_pos = mv_.edge_pos(cc, rr, d);
    float expected = 0.0f;
    switch (d) {
        case 0u: expected = wall_pos - half_t - sx; break;
        case 2u: expected = sx - (wall_pos + half_t); break;
        case 1u: expected = wall_pos - half_t - sy; break;
        default: expected = sy - (wall_pos + half_t); break;
    }
    if (expected < k_maze_fix_min_m || expected > k_maze_fix_max_range_m) return false;
    res_m = range_m - expected;
    if (std::fabs(res_m) > k_maze_fix_gate_m) return false;
    // Further than expected = the robot is further from that wall: move it back along the axis.
    const float step = std::fmax(-k_maze_fix_max_m, std::fmin(k_maze_fix_max_m, k_maze_fix_gain * res_m));
    const float ux = (d == 0u) ? 1.0f : (d == 2u) ? -1.0f : 0.0f;
    const float uy = (d == 1u) ? 1.0f : (d == 3u) ? -1.0f : 0.0f;
    if (!corr_pending_) {
        corr_.dx_m = 0.0f;
        corr_.dy_m = 0.0f;
    }
    corr_.dx_m = std::fmax(-k_maze_fix_max_m, std::fmin(k_maze_fix_max_m, corr_.dx_m - step * ux));
    corr_.dy_m = std::fmax(-k_maze_fix_max_m, std::fmin(k_maze_fix_max_m, corr_.dy_m - step * uy));
    corr_.d_angle_rad = 0.0f;
    corr_.confidence = 1.0f;
    corr_.timestamp_us = t_.now_us;
    corr_.seq += 1u;
    corr_pending_ = true;
    ++maze_fixes_;
    return true;
}

}  // namespace perabot::app
