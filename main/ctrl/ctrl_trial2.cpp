// Task 2: Trial 2 (maze clues). Step 5 (7 Dec): the explorer. The robot starts on the maze entry marker facing +x
// (where Trial 1 ends). LiDAR + sonars on; PERCEPT locks onto the maze walls (heading + grid), CTRL turns the pose by
// the lock, then PERCEPT votes every edge wall / open and sends CTRL its view (maze_view) every 100 ms.
// Button 2 tap = go / stop. At each cell centre CTRL asks PLAN (planning::explore_next: a tour over everything left,
// ending at the exit) and stands until it answers: move one cell (only through edges known open), look (turn so a
// side sonar faces an unknown edge that matters; still unknown after k_maze_look_us = wall), read (drive into an
// unvisited dead end until the colour sensor is over its centre, dwell, reverse out), or done: the clues (shortest
// known entry -> exit path, its turns, the tiles) go to the log and to NVS (TELEM saves them), then the explorer's
// route to the exit cell and out. While driving, L / R / F echoes off known walls correct the pose
// (centring + the front-wall reset). Each arrival prints "cell c,r H lat L fwd F nN" (mm, + lat = the robot was left
// of its pose). Button 1 tap = report (PERCEPT: lines and an ASCII maze). Hold button 2 = end. LED green.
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
    km_.reset();
    std::memset(maze_forced_, 0, sizeof(maze_forced_));
    maze_look_idx_ = -1;
    maze_turn_only_ = false;
    maze_finishing_ = false;
    maze_asked_ = false;
    maze_ask_new_run_ = true;
    maze_col_on_ = false;
    maze_col_pending_ = false;
    maze_dwell_us_ = 0ull;
    maze_looks_ = 0u;
    maze_reads_ = 0u;
    s_maze_path_cells.store(0u);
    s_maze_read_cells.store(0u);
    s_maze_blue_cells.store(0u);
    s_maze_green_cells.store(0u);
    mv_ = maze_view{};
    const maze_view* old_view = nullptr;  // a view left from an earlier task 2 run is void
    (void)s_maze_views.acquire_read(old_view);
    maze_view_floor_ = (old_view != nullptr) ? old_view->seq : 0u;
    use_maze_limits(true);
    s_lidar_on.store(true);
    s_sonar_on.store(true);
    s_maze_lock_req.fetch_add(1u);
    s_maze_on.store(true);
    enter(bench_phase::maze, t_.now_us);
    (void)s_ch_ctrl.push_text(t_.now_us, "task 2: tap 2 go/stop, tap 1 report");
}

void ctrl_loop::maze_end(const char* why) noexcept {
    s_maze_on.store(false);
    use_maze_limits(false);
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
            // Stopped inside a dead end: go on = back out first (from wherever it stands).
            if (ph_ == bench_phase::maze_read || ph_ == bench_phase::maze_back) maze_dwell_us_ = now_us;
            enter(bench_phase::maze, now_us);  // the move stops (no moving phase)
            (void)s_ch_ctrl.push_text(now_us, "maze: stopped (tap 2 = go on)");
        } else if (maze_locked_us_ == 0ull) {
            (void)s_ch_ctrl.push_text(now_us, "maze: no lock yet");
        } else if (maze_c_ >= maze_view::k_cols) {
            (void)s_ch_ctrl.push_text(now_us, "maze: already out (hold 2 = end)");
        } else {
            maze_go_ = true;
            maze_look_idx_ = -1;
            maze_asked_ = false;
            maze_col_on_ = false;  // a read cut by the stop starts again
            if (maze_cells_ == 0u) maze_t0_us_ = now_us;
            motors_on(true);
            (void)s_ch_ctrl.push_text(now_us, "maze: go");
        }
    }
    if (ph_ == bench_phase::maze_drive || ph_ == bench_phase::maze_read || ph_ == bench_phase::maze_back) {
        maze_sonar_fixes();
    }
    if (ph_ == bench_phase::maze_drive && maze_go_) {
        maze_front_guard();
        maze_run_ahead();
    }
    if (ph_ != bench_phase::maze || !maze_go_) return;
    if (maze_dwell_us_ != 0ull) {  // in a dead end: the read, then straight back to the cell it came from
        if (maze_col_pending_ &&
            !maze_colour_step(static_cast<uint8_t>(maze_read_c_), static_cast<uint8_t>(maze_read_r_))) {
            return;
        }
        maze_col_pending_ = false;
        maze_dwell_us_ = 0ull;
        float x0 = maze_px_[0], y0 = maze_py_[0];
        (void)mv_.centre(maze_c_, maze_r_, x0, y0);
        const float a = axis_rad(maze_nh_);
        const float d = (t_.pose.x_m - x0) * std::cos(a) + (t_.pose.y_m - y0) * std::sin(a);
        for (uint8_t id = 0u; id < k_sonars; ++id) maze_ping_ms_[id] = s_sonar_ms[id].load();
        fresh_wheels();
        s_prim.start_drive_distance(t_.pose, -std::fmax(d, 0.005f), k_maze_mps, now_us, k_move_timeout_us);
        enter(bench_phase::maze_back, now_us);
        return;
    }
    if (maze_locked_us_ != 0ull && mv_.seq != 0u && now_us - maze_locked_us_ >= k_maze_settle_us) maze_decide();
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

// PERCEPT's edges into the explorer's model; an edge given up on after a look stays a wall.
void ctrl_loop::maze_sync_model() noexcept {
    for (int r = 0; r < maze_view::k_rows; ++r) {
        for (int c = 0; c < maze_view::k_cols; ++c) {
            for (uint8_t side = 0u; side < 2u; ++side) {  // E and N: every inner edge once (the boundary is fixed)
                const int i = maze_view::index(c, r, side);
                const bool forced = ((maze_forced_[i / 8] >> (i % 8)) & 1u) != 0u;
                const uint8_t e = forced ? 2u : mv_.edge(c, r, side);
                km_.set_edge(static_cast<uint8_t>(c), static_cast<uint8_t>(r), static_cast<planning::heading4>(side),
                             static_cast<planning::edge_state>(e));
            }
        }
    }
}

// At a cell centre (or the entry marker): the explorer's next step. It drives only through edges known open; an edge
// that matters and is still unknown is looked at (a side sonar on it) for k_maze_look_us, then taken as a wall.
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
    maze_sync_model();
    const uint8_t c = static_cast<uint8_t>(maze_c_);
    const uint8_t r = static_cast<uint8_t>(maze_r_);
    const planning::heading4 h = static_cast<planning::heading4>(maze_h_);
    // A look in progress: stand until the edge is known (then plan again), or give up on it (a wall).
    if (maze_look_idx_ >= 0) {
        const planning::heading4 side = static_cast<planning::heading4>(maze_look_side_);
        if (km_.edge(maze_look_c_, maze_look_r_, side) == planning::edge_state::unknown) {
            if (now_us - maze_look_us_ < k_maze_look_us) return;  // wait for the votes
            maze_forced_[maze_look_idx_ / 8] = static_cast<uint8_t>(maze_forced_[maze_look_idx_ / 8] | (1u << (maze_look_idx_ % 8)));
            char line[48];
            std::snprintf(line, sizeof(line), "maze: edge %u,%u %c unknown: wall", maze_look_c_, maze_look_r_,
                          k_heading_names[maze_look_side_]);
            (void)s_ch_ctrl.push_text(now_us, line);
            maze_sync_model();
        }
        maze_look_idx_ = -1;
        maze_asked_ = false;
    }
    // Standing in a dead end not read yet (it drove in by a move while checking the cell): read it here too.
    {
        const bool door = (maze_c_ == geometry::maze_entry_col && maze_r_ == geometry::maze_entry_row) ||
                          (maze_c_ == geometry::maze_exit_col && maze_r_ == geometry::maze_exit_row);
        const uint64_t bit = 1ull << planning::maze_model::index(c, r);
        if (!door && km_.dead_end(c, r) && (s_maze_read_cells.load() & bit) == 0u) {
            if (!maze_colour_step(c, r)) return;  // the colour read (it prints the tile)
            s_maze_read_cells.fetch_or(bit);
            ++maze_reads_;
        }
    }
    // The explorer runs on PLAN (tens of ms on the ESP32: too long for a CTRL tick). Ask, stand until it answers.
    if (!maze_asked_) {
        maze_ask& q = s_maze_asks.acquire_write();
        q.seq = ++maze_ask_seq_;
        q.model = km_;
        q.c = c;
        q.r = r;
        q.h = h;
        q.new_run = maze_ask_new_run_;
        s_maze_asks.publish();
        maze_ask_new_run_ = false;
        maze_asked_ = true;
        maze_ask_us_ = now_us;
        maze_ask_late_ = false;
        return;
    }
    const maze_answer* ans = nullptr;
    (void)s_maze_answers.acquire_read(ans);
    if (ans == nullptr || ans->seq != maze_ask_seq_) {
        if (!maze_ask_late_ && now_us - maze_ask_us_ > 2000000ull) {
            maze_ask_late_ = true;
            (void)s_ch_ctrl.push_text(now_us, "maze: PLAN has not answered for 2 s");
        }
        return;
    }
    maze_asked_ = false;
    const planning::explore_step st = ans->step;
    switch (st.action) {
        case planning::explore_action::move:
            maze_go_dir(static_cast<uint8_t>(st.dir));
            return;
        case planning::explore_action::look:
            maze_look_idx_ = static_cast<int16_t>(maze_view::index(st.edge_c, st.edge_r, static_cast<uint8_t>(st.edge_side)));
            maze_look_c_ = st.edge_c;
            maze_look_r_ = st.edge_r;
            maze_look_side_ = static_cast<uint8_t>(st.edge_side);
            maze_look_us_ = now_us;
            ++maze_looks_;
            if (st.dir != h) maze_turn_to(static_cast<uint8_t>(st.dir));
            return;
        case planning::explore_action::read: {
            // In until the colour sensor (ahead of the axle) is over the dead end's centre; out backwards.
            maze_read_c_ = static_cast<int8_t>(st.target_c);
            maze_read_r_ = static_cast<int8_t>(st.target_r);
            maze_nh_ = static_cast<uint8_t>(st.dir);
            float x0 = 0.0f, y0 = 0.0f, x1 = 0.0f, y1 = 0.0f;
            if (!mv_.centre(maze_c_, maze_r_, x0, y0) || !mv_.centre(st.target_c, st.target_r, x1, y1)) {
                maze_go_ = false;
                (void)s_ch_ctrl.push_text(now_us, "maze: no centre for the dead end");
                return;
            }
            const float a = axis_rad(maze_nh_);
            x1 -= std::cos(a) * geometry::colour_sensor_x_m;
            y1 -= std::sin(a) * geometry::colour_sensor_x_m;
            if (std::fabs(core::wrap_angle_rad(a - t_.pose.angle_rad)) > k_maze_fix_axis_tol_rad) {
                maze_turn_to(maze_nh_);  // turn first; the next decision sends it in
                return;
            }
            maze_px_[0] = x0;
            maze_py_[0] = y0;
            maze_px_[1] = x1;
            maze_py_[1] = y1;
            maze_read_in_m_ = std::hypot(x1 - x0, y1 - y0);
            for (uint8_t id = 0u; id < k_sonars; ++id) maze_ping_ms_[id] = s_sonar_ms[id].load();
            fresh_wheels();
            s_prim.start_follow_path(maze_px_, maze_py_, 2u, k_maze_mps, now_us, k_move_timeout_us);
            enter(bench_phase::maze_read, now_us);
            return;
        }
        case planning::explore_action::done:
        default:
            if (!maze_finishing_) maze_finish();  // the clues, once
            if (maze_c_ == geometry::maze_exit_col && maze_r_ == geometry::maze_exit_row) {
                maze_leaving_ = true;
                maze_go_dir(0u);  // out through the exit
            } else if (st.exit_route) {
                maze_go_dir(static_cast<uint8_t>(st.dir));  // the cheapest known route to the exit cell
            } else {
                maze_go_ = false;
                (void)s_ch_ctrl.push_text(now_us, "maze: no known way to the exit");
            }
            return;
    }
}

// Turn on the spot to grid heading h (a look: no drive after it).
void ctrl_loop::maze_turn_to(uint8_t h) noexcept {
    maze_nh_ = h;
    maze_turn_only_ = true;
    fresh_wheels();
    s_prim.start_turn_to(t_.pose, axis_rad(h), k_maze_turn_radps, t_.now_us, k_move_timeout_us);
    enter(bench_phase::maze_turn, t_.now_us);
}

// One cell in direction h (the exit edge too, when maze_leaving_): turn first if the heading is off.
void ctrl_loop::maze_go_dir(uint8_t h) noexcept {
    const uint64_t now_us = t_.now_us;
    maze_nh_ = h;
    maze_turn_only_ = false;
    int nc = 0, nr = 0;
    step_cell(maze_c_, maze_r_, h, nc, nr);
    const float target = axis_rad(h);
    if (std::fabs(core::wrap_angle_rad(target - t_.pose.angle_rad)) > k_maze_fix_axis_tol_rad) {
        maze_nc_ = static_cast<int8_t>(nc);
        maze_nr_ = static_cast<int8_t>(nr);
        fresh_wheels();
        s_prim.start_turn_to(t_.pose, target, k_maze_turn_radps, now_us, k_move_timeout_us);
        enter(bench_phase::maze_turn, now_us);
    } else {
        maze_drive_to(nc, nr);
    }
}

// Explored: the clues from the known maze (shortest entry -> exit path through known-open edges, its turns), to the
// log, the dashboard (record 48 path cells) and NVS (TELEM saves it); then the shortest known route out of the exit.
void ctrl_loop::maze_finish() noexcept {
    const uint64_t now_us = t_.now_us;
    planning::maze_path p{};
    char line[48];
    std::snprintf(line, sizeof(line), "maze: explored, %u cells %u looks %u reads", maze_cells_ % 1000u,
                  maze_looks_ % 1000u, maze_reads_ % 100u);
    (void)s_ch_ctrl.push_text(now_us, line);
    if (planning::shortest_path(km_, geometry::maze_entry_col, geometry::maze_entry_row, planning::heading4::east,
                                geometry::maze_exit_col, geometry::maze_exit_row, false, p)) {
        const planning::turn_count tc = planning::count_turns(p, planning::heading4::east, false);
        uint64_t mask = 0u;
        for (uint8_t i = 0u; i < p.n; ++i) mask |= 1ull << planning::maze_model::index(p.c[i], p.r[i]);
        s_maze_path_cells.store(mask);
        uint8_t blue = 0u, green = 0u;
        for (uint8_t r = 0u; r < planning::maze_model::k_rows; ++r) {
            for (uint8_t c = 0u; c < planning::maze_model::k_cols; ++c) {
                if (km_.tile(c, r) == core::colour_class::colour_blue) ++blue;
                if (km_.tile(c, r) == core::colour_class::colour_green) ++green;
            }
        }
        s_clues = core::maze_clues{};
        s_clues.blue_tiles = blue;
        s_clues.green_tiles = green;
        s_clues.right_turns = tc.right;
        s_clues.left_turns = tc.left;
        s_clues.confidence = 1.0f;
        s_clues.valid = true;
        s_clues_save_req.fetch_add(1u);
        std::snprintf(line, sizeof(line), "clues: blue %u green %u right %u left %u", blue, green, tc.right, tc.left);
        (void)s_ch_ctrl.push_text(now_us, line);
        std::snprintf(line, sizeof(line), "clues: path %u cells, %u u-turns", p.n, tc.u_turns);
        (void)s_ch_ctrl.push_text(now_us, line);
    } else {
        (void)s_ch_ctrl.push_text(now_us, "clues: no known entry-exit path");
    }
    maze_finishing_ = true;  // from now on the explorer's answers are the route out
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
    maze_run_c_[1] = static_cast<int8_t>(maze_leaving_ ? k_run_out : c);
    maze_run_r_[1] = static_cast<int8_t>(r);
    maze_run_h_[1] = maze_nh_;
    maze_run_n_ = 2u;
    maze_run_next_ = 1u;
    maze_pre_asked_ = false;
    maze_pre_look_ = false;
    maze_guard_c_ = -1;
    maze_lat_mm_ = 0;
    maze_fwd_mm_ = 0;
    maze_fixes_ = 0u;
    for (uint8_t id = 0u; id < k_sonars; ++id) maze_ping_ms_[id] = s_sonar_ms[id].load();  // new pings only
    fresh_wheels();
    s_prim.start_follow_path(maze_px_, maze_py_, 2u, k_maze_mps, now_us, k_move_timeout_us);
    enter(bench_phase::maze_drive, now_us);
}

// Driving a leg: book every cell centre passed on the way (not the last: maze_move_done does that one), and near
// the last one ask PLAN what it would do there. Straight on (a move, or the route out, in the same direction; or out
// through the exit) = the next cell is added to the leg; a 90 deg turn = a corner arc (radius k_maze_arc_r_m, tangent
// to both centrelines: the robot never stops in that cell) then the next cell. "Look": ask again with each new maze
// view until k_maze_reask_min_m before the centre. Anything else: stop there and decide.
void ctrl_loop::maze_run_ahead() noexcept {
    const uint64_t now_us = t_.now_us;
    while (maze_run_next_ + 1u < maze_run_n_) {  // points passed (each along its own heading)
        const uint8_t k = maze_run_next_;
        const float a = axis_rad(maze_run_h_[k]);
        if ((t_.pose.x_m - maze_px_[k]) * std::cos(a) + (t_.pose.y_m - maze_py_[k]) * std::sin(a) < 0.0f) break;
        if (maze_run_c_[k] >= 0) maze_arrive(maze_run_c_[k], maze_run_r_[k], maze_run_h_[k]);
        ++maze_run_next_;
    }
    const uint8_t last = static_cast<uint8_t>(maze_run_n_ - 1u);
    if (maze_leaving_ || maze_run_c_[last] < 0) return;
    if (maze_run_n_ + k_arc_points + 2u > k_maze_run_max) {  // room for a corner: drop the points passed
        const uint8_t drop = static_cast<uint8_t>(maze_run_next_ - 1u);
        if (drop == 0u) return;
        for (uint8_t i = drop; i < maze_run_n_; ++i) {
            maze_px_[i - drop] = maze_px_[i];
            maze_py_[i - drop] = maze_py_[i];
            maze_run_c_[i - drop] = maze_run_c_[i];
            maze_run_r_[i - drop] = maze_run_r_[i];
            maze_run_h_[i - drop] = maze_run_h_[i];
        }
        maze_run_n_ = static_cast<uint8_t>(maze_run_n_ - drop);
        maze_run_next_ = static_cast<uint8_t>(maze_run_next_ - drop);
        return;  // the next tick goes on (the path is handed over with the next change)
    }
    const uint8_t lh = maze_run_h_[last];
    const float la = axis_rad(lh);
    const float to_end = (maze_px_[last] - t_.pose.x_m) * std::cos(la) + (maze_py_[last] - t_.pose.y_m) * std::sin(la);
    if (maze_pre_asked_ && maze_pre_seq_ == 0u) {
        // Answered "look": an edge of that cell was unknown (often just after a corner arc, when LiDAR votes are
        // off while turning). It is usually seen on the way in: ask again with each new view while it can go on.
        if (!maze_pre_look_ || mv_.seq == maze_pre_view_ || to_end < k_maze_reask_min_m) return;
        maze_pre_asked_ = false;
    }
    if (!maze_pre_asked_) {
        if (to_end > k_maze_ask_ahead_m) return;
        maze_sync_model();
        maze_ask& q = s_maze_asks.acquire_write();
        q.seq = ++maze_ask_seq_;
        q.model = km_;
        q.model.set_visited(static_cast<uint8_t>(maze_run_c_[last]), static_cast<uint8_t>(maze_run_r_[last]));
        q.c = static_cast<uint8_t>(maze_run_c_[last]);
        q.r = static_cast<uint8_t>(maze_run_r_[last]);
        q.h = static_cast<planning::heading4>(lh);
        q.new_run = maze_ask_new_run_;
        s_maze_asks.publish();
        maze_ask_new_run_ = false;
        maze_pre_asked_ = true;
        maze_pre_seq_ = maze_ask_seq_;
        maze_pre_look_ = false;
        maze_pre_view_ = mv_.seq;
        return;
    }
    if (maze_pre_seq_ == 0u) return;  // answered already (it said stop there)
    const maze_answer* ans = nullptr;
    (void)s_maze_answers.acquire_read(ans);
    if (ans == nullptr || ans->seq != maze_pre_seq_) return;
    maze_pre_seq_ = 0u;
    const planning::explore_step& st = ans->step;
    maze_pre_look_ = st.action == planning::explore_action::look;
    const int lc = maze_run_c_[last], lr = maze_run_r_[last];
    const bool at_exit = lc == geometry::maze_exit_col && lr == geometry::maze_exit_row;
    const bool done = st.action == planning::explore_action::done;
    uint8_t dir = 0xFFu;
    bool out = false;
    if (st.action == planning::explore_action::move || (done && st.exit_route)) {
        dir = static_cast<uint8_t>(st.dir);
    } else if (done && at_exit && lh == 0u) {
        dir = 0u;
        out = true;
    }
    if (dir > 3u) return;
    const bool straight = dir == lh;
    const bool corner = dir == static_cast<uint8_t>((lh + 1u) & 3u) || dir == static_cast<uint8_t>((lh + 3u) & 3u);
    // Too late to go on smoothly (straight: under 1 cm; a corner needs its arc start ahead): stop there instead.
    if (!(straight || corner) || to_end < (straight ? 0.01f : k_maze_arc_r_m + 0.01f)) return;
    if (done && !maze_finishing_) maze_finish();  // the clues, once (it keeps driving)
    float nx = 0.0f, ny = 0.0f;
    int nc = k_run_out, nr = 0;
    if (out) {
        nx = maze_px_[last] + k_maze_exit_out_m;
        ny = maze_py_[last];
        maze_leaving_ = true;
    } else {
        step_cell(lc, lr, dir, nc, nr);
        if (!mv_.centre(nc, nr, nx, ny)) return;
    }
    if (corner) {
        // The corner cell is booked where the arc starts; the arc points are not cells.
        const float ix = std::cos(la), iy = std::sin(la);
        const float oa = axis_rad(dir);
        const float ox = std::cos(oa), oy = std::sin(oa);
        const float cx = maze_px_[last], cy = maze_py_[last];
        const float r_m = k_maze_arc_r_m;
        maze_px_[last] = cx - r_m * ix;
        maze_py_[last] = cy - r_m * iy;
        const float acx = maze_px_[last] + r_m * ox, acy = maze_py_[last] + r_m * oy;  // the arc's centre
        for (uint8_t k = 1u; k <= k_arc_points; ++k) {
            const float t = 0.5f * core::k_pi * static_cast<float>(k) / static_cast<float>(k_arc_points);
            maze_px_[maze_run_n_] = acx - r_m * ox * std::cos(t) + r_m * ix * std::sin(t);
            maze_py_[maze_run_n_] = acy - r_m * oy * std::cos(t) + r_m * iy * std::sin(t);
            maze_run_c_[maze_run_n_] = k_run_arc;
            maze_run_r_[maze_run_n_] = 0;
            maze_run_h_[maze_run_n_] = (k * 2u < k_arc_points) ? lh : dir;  // pass test: first half along the way in
            ++maze_run_n_;
        }
    }
    maze_px_[maze_run_n_] = nx;
    maze_py_[maze_run_n_] = ny;
    maze_run_c_[maze_run_n_] = static_cast<int8_t>(nc);
    maze_run_r_[maze_run_n_] = static_cast<int8_t>(nr);
    maze_run_h_[maze_run_n_] = dir;
    ++maze_run_n_;
    if (!out) {
        maze_nc_ = static_cast<int8_t>(nc);
        maze_nr_ = static_cast<int8_t>(nr);
    }
    maze_nh_ = dir;
    maze_pre_asked_ = false;
    maze_pre_look_ = false;
    s_prim.update_path(maze_px_, maze_py_, maze_run_n_);
    s_prim.restart_timeout(now_us);
}

// A cell centre reached (or a corner cell's arc start): book it (position, heading, visited, the log line), the
// sonar counts start again.
void ctrl_loop::maze_arrive(int c, int r, uint8_t h) noexcept {
    maze_c_ = static_cast<int8_t>(c);
    maze_r_ = static_cast<int8_t>(r);
    maze_h_ = h;
    ++maze_cells_;
    km_.set_visited(static_cast<uint8_t>(c), static_cast<uint8_t>(r));
    char line[48];
    std::snprintf(line, sizeof(line), "cell %d,%d %c lat %+d fwd %+d n%u", maze_c_, maze_r_,
                  k_heading_names[maze_h_], maze_lat_mm_, maze_fwd_mm_, maze_fixes_);
    (void)s_ch_ctrl.push_text(t_.now_us, line);
    maze_lat_mm_ = 0;
    maze_fwd_mm_ = 0;
    maze_fixes_ = 0u;
}

void ctrl_loop::maze_move_done(bool ok) noexcept {
    const uint64_t now_us = t_.now_us;
    if (!ok) {
        maze_go_ = false;
        if (ph_ == bench_phase::maze_read || ph_ == bench_phase::maze_back) maze_dwell_us_ = now_us;  // back out
        enter(bench_phase::maze, now_us);
        (void)s_ch_ctrl.push_text(now_us, "maze: move timed out (tap 2 = go on)");
        return;
    }
    if (ph_ == bench_phase::maze_turn) {
        if (maze_turn_only_) {  // a look (or a read's turn): stand, the next decision goes on
            maze_turn_only_ = false;
            maze_h_ = maze_nh_;
            maze_look_us_ = now_us;
            enter(bench_phase::maze, now_us);
        } else {
            maze_drive_to(maze_nc_, maze_nr_);
        }
        return;
    }
    char line[48];
    if (ph_ == bench_phase::maze_read) {  // in the dead end: dwell (the colour read), then back out
        km_.set_visited(static_cast<uint8_t>(maze_read_c_), static_cast<uint8_t>(maze_read_r_));
        s_maze_read_cells.fetch_or(1ull << planning::maze_model::index(static_cast<uint8_t>(maze_read_c_),
                                                                      static_cast<uint8_t>(maze_read_r_)));
        ++maze_reads_;
        maze_dwell_us_ = now_us;
        maze_col_on_ = false;
        maze_col_pending_ = true;
        std::snprintf(line, sizeof(line), "in %d,%d: reading (fwd %+d n%u)", maze_read_c_, maze_read_r_,
                      maze_fwd_mm_, maze_fixes_);
        (void)s_ch_ctrl.push_text(now_us, line);
        enter(bench_phase::maze, now_us);
        return;
    }
    if (ph_ == bench_phase::maze_back) {
        maze_h_ = maze_nh_;  // reversed out: still facing the dead end
        maze_cells_ = static_cast<uint16_t>(maze_cells_ + 2u);
        std::snprintf(line, sizeof(line), "back at %d,%d %c lat %+d n%u", maze_c_, maze_r_, k_heading_names[maze_h_],
                      maze_lat_mm_, maze_fixes_);
        (void)s_ch_ctrl.push_text(now_us, line);
        enter(bench_phase::maze, now_us);
        return;
    }
    if (maze_leaving_) {
        while (maze_run_next_ + 1u < maze_run_n_) {  // the exit cell, if it was passed without a stop
            const uint8_t k = maze_run_next_;
            if (maze_run_c_[k] >= 0) maze_arrive(maze_run_c_[k], maze_run_r_[k], maze_run_h_[k]);
            ++maze_run_next_;
        }
        maze_leaving_ = false;
        maze_go_ = false;
        maze_c_ = static_cast<int8_t>(maze_view::k_cols);  // outside, past the exit
        enter(bench_phase::maze, now_us);
        std::snprintf(line, sizeof(line), "maze: out, %u cells, %u s", maze_cells_,
                      static_cast<unsigned>((now_us - maze_t0_us_) / 1000000ull));
        (void)s_ch_ctrl.push_text(now_us, line);
        return;
    }
    maze_arrive(maze_nc_, maze_nr_, maze_nh_);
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

// Front-wall guard (9 Dec): the leg ends at a cell with a measured wall ahead. After a long straight the pose can be
// a few cm long (beyond the pose fix's 4 cm gate, or faster than its 4 mm steps): the robot then touches that wall.
// A front echo from that wall (on its middle, 2 agreeing) nearer than the pose says by over k_maze_guard_min_m pulls
// the leg's end back by the difference (at most k_maze_guard_max_m; never further on; back to the plan when the
// echoes agree again). The sonar is blind under ~3 cm: the last shift stays for the final cm. Nothing else changes.
void ctrl_loop::maze_front_guard() noexcept {
    const uint32_t ms = s_sonar_ms[0].load();
    if (ms == maze_guard_ms_) return;
    maze_guard_ms_ = ms;
    if (maze_leaving_ || maze_run_n_ < 2u || mv_.seq == 0u) return;
    const uint8_t last = static_cast<uint8_t>(maze_run_n_ - 1u);
    const int lc = maze_run_c_[last], lr = maze_run_r_[last];
    const uint8_t lh = maze_run_h_[last];
    if (lc < 0) return;
    if (lc != maze_guard_c_ || lr != maze_guard_r_ || lh != maze_guard_h_) {  // a new leg end: remember its plan
        maze_guard_c_ = static_cast<int8_t>(lc);
        maze_guard_r_ = static_cast<int8_t>(lr);
        maze_guard_h_ = lh;
        maze_guard_x_ = maze_px_[last];
        maze_guard_y_ = maze_py_[last];
        maze_guard_mm_ = 0;
    }
    if (mv_.edge(lc, lr, lh) != 2u) return;  // no measured wall ahead of the leg's end
    const core::pose& p = t_.pose;
    if (std::fabs(core::wrap_angle_rad(p.angle_rad - axis_rad(lh))) > k_maze_fix_axis_tol_rad ||
        std::fabs(p.turn_rate_radps) > k_maze_fix_max_turn_radps) {
        return;
    }
    const uint32_t mm = s_sonar_mm[0].load();
    if (mm == 0u || s_sonar_streak[0].load() < 2u) return;
    const float range = static_cast<float>(mm) * 0.001f + tuning::maze_sonar_bias_m;
    const auto& sp = geometry::sonar_poses[0];
    const float sx = p.x_m + std::cos(p.angle_rad) * sp.x_m - std::sin(p.angle_rad) * sp.y_m;
    const float sy = p.y_m + std::sin(p.angle_rad) * sp.x_m + std::cos(p.angle_rad) * sp.y_m;
    const bool ew = (lh == 0u || lh == 2u);
    const float sgn = (lh == 0u || lh == 1u) ? 1.0f : -1.0f;
    // Along the axis of travel: the face of that wall segment (its own measured position) and the sensor.
    const float face = sgn * mv_.edge_pos(lc, lr, lh) - 0.5f * geometry::maze_wall_thick_m;
    const float expected = face - sgn * (ew ? sx : sy);
    if (expected < k_maze_fix_min_m || expected > k_maze_guard_range_m) return;
    // The sensor on the middle of that edge (not a neighbour's wall on the same line, not a post).
    const float f = ew ? (sy - mv_.ly_m[lr]) / (mv_.ly_m[lr + 1] - mv_.ly_m[lr])
                       : (sx - mv_.lx_m[lc]) / (mv_.lx_m[lc + 1] - mv_.lx_m[lc]);
    if (f < 0.2f || f > 0.8f) return;
    const float delta = range - expected;  // < 0: the wall is nearer than the pose says
    if (delta < -k_maze_guard_gate_m) return;  // not that wall (something nearer)
    const float shift = (delta < -k_maze_guard_min_m) ? std::fmax(delta, -k_maze_guard_max_m) : 0.0f;
    const float ux = (lh == 0u) ? 1.0f : (lh == 2u) ? -1.0f : 0.0f;
    const float uy = (lh == 1u) ? 1.0f : (lh == 3u) ? -1.0f : 0.0f;
    const float nx = maze_guard_x_ + shift * ux;
    const float ny = maze_guard_y_ + shift * uy;
    if (std::fabs(nx - maze_px_[last]) + std::fabs(ny - maze_py_[last]) < 0.002f) return;
    maze_px_[last] = nx;
    maze_py_[last] = ny;
    s_prim.update_path(maze_px_, maze_py_, maze_run_n_);
    const int16_t shift_mm = static_cast<int16_t>(std::lround(shift * 1000.0f));
    if (shift_mm < maze_guard_mm_ - 9) {  // the first pull back, then each further cm
        maze_guard_mm_ = shift_mm;
        char line[48];
        std::snprintf(line, sizeof(line), "front guard %d,%d: end %d mm", lc, lr, shift_mm);
        (void)s_ch_ctrl.push_text(t_.now_us, line);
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

// One dead end's tile: reads until one is clear or two agree (k_tile_max_reads, k_maze_colour_max_us at most). A tile
// that stays unknown counts as none (floor): the TELEM line says so, check it.
bool ctrl_loop::maze_colour_step(uint8_t c, uint8_t r) noexcept {
    const uint64_t now_us = t_.now_us;
    core::colour_sample cs{};
    const bool have = s_colour_mbox.read(cs);
    if (!maze_col_on_) {
        maze_col_on_ = true;
        maze_col_t0_us_ = now_us;
        maze_col_seq_ = have ? cs.seq : 0u;
        maze_col_n_ = 0u;
        maze_col_last_ = core::colour_class::colour_unknown;
        maze_col_best_ = core::colour_class::colour_unknown;
        maze_col_best_margin_ = -1.0f;
        s_colour_read_req.fetch_add(1u);
        return false;
    }
    bool done = now_us - maze_col_t0_us_ > k_maze_colour_max_us;
    core::colour_class col = maze_col_best_;
    if (have && cs.seq != maze_col_seq_) {
        maze_col_seq_ = cs.seq;
        ++maze_col_n_;
        perception::colour_refs refs{};
        const bool calibrated = s_colour_refs_mbox.read(refs) && refs.have != 0u;
        if (!calibrated) refs = perception::colour_refs{};
        const perception::tile_result t = perception::classify_tile(cs, refs);
        char line[64];
        std::snprintf(line, sizeof(line), "t %u,%u#%u %s d%d m%d %u/%u/%u/%u", c, r, maze_col_n_, tile_name(t.colour),
                      pct(t.dist[static_cast<uint8_t>(t.best)]), pct(t.margin), cs.raw_off, cs.raw_r, cs.raw_g, cs.raw_b);
        (void)s_ch_ctrl.push_text(now_us, line);
        const bool known = t.colour != core::colour_class::colour_unknown && cs.status == core::sample_status::ok;
        if (known && t.margin > maze_col_best_margin_) {
            maze_col_best_margin_ = t.margin;
            maze_col_best_ = t.colour;
        }
        if (known && (t.margin >= k_tile_clear_margin ||
                      (t.colour == maze_col_last_ && t.margin >= k_tile_agree_margin))) {
            col = t.colour;
            done = true;
        } else {
            col = maze_col_best_;
            done = done || !calibrated || maze_col_n_ >= k_tile_max_reads;
        }
        if (known && t.margin >= k_tile_agree_margin) maze_col_last_ = t.colour;
        if (!done) s_colour_read_req.fetch_add(1u);
    }
    if (!done) return false;
    maze_col_on_ = false;
    km_.set_tile(c, r, col);
    const uint64_t bit = 1ull << planning::maze_model::index(c, r);
    if (col == core::colour_class::colour_blue) s_maze_blue_cells.fetch_or(bit);
    if (col == core::colour_class::colour_green) s_maze_green_cells.fetch_or(bit);
    char line[48];
    std::snprintf(line, sizeof(line), "read %u,%u: %s (%u reads)", c, r, tile_name(col), maze_col_n_);
    (void)s_ch_ctrl.push_text(now_us, line);
    return true;
}

}  // namespace perabot::app
