// PERCEPT, task 2 (Trial 2 step 3): the maze lock and the wall evidence, robot standing on the entry marker.
//  1. collect: k_mz_collect_us of LiDAR points within maze_lidar_max_m and the maze area (map frame, beam order) once
//     the LiDAR is in its rpm band -> perception::fit_maze_grid about the robot (heading + grid). Up to 3 tries; then the nominal grid.
//  2. CTRL turns the pose by the lock's rotation (s_maze_lock_mbox -> s_maze_applied); the evidence starts then, in
//     the corrected frame, from every LiDAR beam, the L / R sonar pings and F echoes (open votes only;
//     perception::maze_evidence).
//  3. Every second the cells go to the dashboard (record 48); a report (button 1) prints the lines and an ASCII maze.
// LiDAR points: tag 0 up to maze_lidar_max_m (used), 251 further up to 3 m (shown only).
#include <cmath>

#include "esp_heap_caps.h"

#include "app.h"

namespace perabot::app {

namespace {
constexpr uint64_t k_mz_collect_us = 1500000ull;
constexpr uint8_t k_mz_lock_tries = 3u;
constexpr uint64_t k_mz_cells_period_us = 1000000ull;
constexpr float k_mz_show_m = 3.0f;
constexpr float k_mz_axis_tol_rad = 10.0f * core::k_deg_to_rad;  // side sonars count only near a grid axis
constexpr uint8_t k_sonar_front = 0u;
constexpr uint8_t k_sonar_left = 3u;                              // geometry::sonar_poses order F FL FR L R
constexpr uint8_t k_sonar_right = 4u;
constexpr uint8_t k_mz_report_lines_per_tick = 2u;
constexpr float k_mz_vote_max_turn_radps = 0.3f;
// The lock takes points only inside the maze's nominal area + this margin: the Section 1 wall (x 1.22, behind the
// robot on the entry marker) is off the maze grid's phase and would pull the fit.
constexpr float k_mz_area_margin_m = 0.05f;
constexpr float k_mz_x_min = geometry::maze_origin_x_m - k_mz_area_margin_m;
constexpr float k_mz_x_max = geometry::maze_origin_x_m + geometry::maze_cols * geometry::maze_cell_pitch_m +
                             k_mz_area_margin_m;
constexpr float k_mz_y_min = geometry::maze_origin_y_m - k_mz_area_margin_m;
constexpr float k_mz_y_max = geometry::maze_origin_y_m + geometry::maze_rows * geometry::maze_cell_pitch_m +
                             k_mz_area_margin_m;

enum class mz_state : uint8_t { idle, collect, wait_apply, voting };

perception::maze_lock_work* s_mz_work = nullptr;  // PSRAM
perception::maze_evidence s_mz_ev;
mz_state s_mz = mz_state::idle;
uint32_t s_mz_req_seen = 0u;
uint32_t s_mz_report_seen = 0u;
uint32_t s_mz_seq = 0u;          // lock messages sent
uint8_t s_mz_tries = 0u;
uint64_t s_mz_collect_from_us = 0ull;
uint32_t s_mz_n = 0u;            // points collected
perception::maze_grid s_mz_grid{};
uint64_t s_mz_last_cells_us = 0ull;
uint8_t s_mz_report_line = 0xFFu;  // report line being printed (0xFF none)
uint32_t s_mz_pings = 0u;
uint64_t s_mz_last_view_us = 0ull;
uint32_t s_mz_view_seq = 0u;
uint64_t s_mz_visited = 0u;      // bit r * cols + c: the robot's centre has been in that cell
constexpr uint64_t k_mz_view_period_us = 100000ull;

void mz_send_view() {
    maze_view& v = s_maze_views.acquire_write();
    v = maze_view{};
    v.seq = ++s_mz_view_seq;
    for (int k = 0; k <= maze_view::k_cols; ++k) v.lx_m[k] = s_mz_ev.line_x(static_cast<uint8_t>(k));
    for (int k = 0; k <= maze_view::k_rows; ++k) v.ly_m[k] = s_mz_ev.line_y(static_cast<uint8_t>(k));
    for (int r = 0; r < maze_view::k_rows; ++r) {
        for (int c = 0; c < maze_view::k_cols; ++c) {
            for (uint8_t side = 0u; side < 4u; ++side) {
                const uint8_t uc = static_cast<uint8_t>(c), ur = static_cast<uint8_t>(r);
                v.set(c, r, side, static_cast<uint8_t>(s_mz_ev.state(uc, ur, side)));
                const float line = (side == 0u) ? v.lx_m[c + 1] : (side == 2u) ? v.lx_m[c]
                                 : (side == 1u) ? v.ly_m[r + 1] : v.ly_m[r];
                const long off = std::lround((s_mz_ev.edge_pos(uc, ur, side) - line) * 1000.0f);
                v.off_mm[maze_view::index(c, r, side)] = static_cast<int8_t>((off > 127) ? 127 : (off < -127) ? -127 : off);
            }
        }
    }
    s_maze_views.publish();
}

void mz_mark_visited() {
    core::pose p{};
    uint8_t c = 0u, r = 0u;
    if (s_hist.newest(p) && s_mz_ev.cell_of(p.x_m, p.y_m, c, r)) {
        s_mz_visited |= 1ull << (r * perception::maze_evidence::k_cols + c);
    }
}

perception::maze_grid nominal_grid() {
    perception::maze_grid g{};
    g.x0_m = geometry::maze_origin_x_m;
    g.y0_m = geometry::maze_origin_y_m;
    g.pitch_m = geometry::maze_cell_pitch_m;
    return g;
}

void mz_text(uint64_t now_us, const char* line) {
    (void)s_ch_percept.push_text(now_us, line);
    std::printf("%s\n", line);
}

void mz_send_lock(uint64_t now_us, bool ok, float rot_rad, float px, float py) {
    maze_lock_msg m{};
    m.seq = ++s_mz_seq;
    m.ok = ok;
    m.rot_rad = rot_rad;
    m.pivot_x_m = px;
    m.pivot_y_m = py;
    s_maze_lock_mbox.write(m);
    s_mz = mz_state::wait_apply;
    (void)now_us;
}

void mz_fit(uint64_t now_us) {
    core::pose p{};
    if (!s_hist.newest(p) || s_mz_work == nullptr) return;
    const perception::maze_lock_params prm{};
    const perception::maze_lock_result r =
        perception::fit_maze_grid(s_loc_x, s_loc_y, s_mz_n, p.x_m, p.y_m, prm, *s_mz_work);
    char line[64];
    std::snprintf(line, sizeof(line), "lock %s n%" PRIu32 " x%u y%u r%d/%d", r.ok ? "ok" : "FAIL", s_mz_n,
                  r.n_xwall, r.n_ywall, static_cast<int>(std::lround(r.resultant_x * 100.0f)),
                  static_cast<int>(std::lround(r.resultant_y * 100.0f)));
    mz_text(now_us, line);
    if (r.ok) {
        std::snprintf(line, sizeof(line), "lock rot %+.2f deg x0 %d y0 %d mm", r.rot_rad * core::k_rad_to_deg,
                      static_cast<int>(std::lround(r.grid.x0_m * 1000.0f)),
                      static_cast<int>(std::lround(r.grid.y0_m * 1000.0f)));
        mz_text(now_us, line);
        s_mz_grid = r.grid;
        mz_send_lock(now_us, true, r.rot_rad, p.x_m, p.y_m);
    } else if (++s_mz_tries < k_mz_lock_tries) {
        s_mz = mz_state::collect;
        s_mz_collect_from_us = 0ull;
        s_mz_n = 0u;
    } else {
        mz_text(now_us, "lock: no fit, nominal grid");
        s_mz_grid = nominal_grid();
        mz_send_lock(now_us, false, 0.0f, p.x_m, p.y_m);
    }
}

// The dashboard's wall byte for one cell: b0-b3 wall N E S W, b4-b7 known (our sides: 0 E, 1 N, 2 W, 3 S).
uint8_t mz_walls(uint8_t c, uint8_t r) {
    constexpr uint8_t k_side_of_bit[4] = {1u, 0u, 3u, 2u};  // N E S W
    uint8_t w = 0u;
    for (uint8_t b = 0u; b < 4u; ++b) {
        const perception::edge_vote v = s_mz_ev.state(c, r, k_side_of_bit[b]);
        if (v != perception::edge_vote::unknown) w |= static_cast<uint8_t>(1u << (b + 4u));
        if (v == perception::edge_vote::wall) w |= static_cast<uint8_t>(1u << b);
    }
    return w;
}

void mz_send_cells(uint64_t now_us) {
    constexpr uint8_t cols = perception::maze_evidence::k_cols;
    constexpr uint8_t rows = perception::maze_evidence::k_rows;
    const uint64_t path_cells = s_maze_path_cells.load();
    const uint64_t read_cells = s_maze_read_cells.load();
    const uint64_t blue_cells = s_maze_blue_cells.load();
    const uint64_t green_cells = s_maze_green_cells.load();
    core::telem_maze_cells rec{};
    rec.cols = cols;
    rec.rows = rows;
    uint8_t n = 0u;
    for (uint8_t i = 0u; i < cols * rows; ++i) n = static_cast<uint8_t>(n + ((s_mz_visited >> i) & 1u));
    rec.explored = n;
    for (uint8_t r = 0u; r < rows; ++r) {
        for (uint8_t c = 0u; c < cols; ++c) {
            core::telem_maze_cell& cell = rec.cells[rec.count];
            cell.index = static_cast<uint8_t>(r * cols + c);
            cell.walls = mz_walls(c, r);
            // Tile: 1 blue, 2 green (read), 3 = a dead end (3 known walls + 1 known opening, not the entry / exit cell)
            // not read yet, else 0.
            const bool door = (c == geometry::maze_entry_col && r == geometry::maze_entry_row) ||
                              (c == geometry::maze_exit_col && r == geometry::maze_exit_row);
            const uint8_t wb = cell.walls & 0x0Fu;
            const bool dead = !door && (cell.walls & 0xF0u) == 0xF0u &&
                              (wb == 0x7u || wb == 0xBu || wb == 0xDu || wb == 0xEu);
            const bool read = ((read_cells >> cell.index) & 1u) != 0u;
            cell.tile = ((blue_cells >> cell.index) & 1u) != 0u    ? 1u
                        : ((green_cells >> cell.index) & 1u) != 0u ? 2u
                        : (dead && !read)                          ? 3u
                                                                   : 0u;
            cell.cell_flags = static_cast<uint8_t>(((s_mz_visited >> cell.index) & 1u) | (dead ? 2u : 0u) |
                                                   (((path_cells >> cell.index) & 1u) != 0u ? 4u : 0u));
            if (++rec.count == 11u) {
                (void)s_ch_percept.push(now_us, core::telem_record_type::maze_cells, &rec, sizeof(rec));
                rec.count = 0u;
            }
        }
    }
    if (rec.count > 0u) (void)s_ch_percept.push(now_us, core::telem_record_type::maze_cells, &rec, sizeof(rec));
}

char mz_edge_char(perception::edge_vote v, char wall) {
    return (v == perception::edge_vote::wall) ? wall : (v == perception::edge_vote::open) ? ' ' : '?';
}

// Report line k: 0 counts, 1 pitch, 2-3 x lines, 4-5 y lines, 6-7 hits, then the ASCII maze top (north) first:
// 8 + 2 * (9 - k) = horizontal line k, the line after it = cell row k - 1. False when done.
bool mz_report_line(uint64_t now_us, uint8_t i) {
    constexpr uint8_t cols = perception::maze_evidence::k_cols;
    constexpr uint8_t rows = perception::maze_evidence::k_rows;
    char line[64];
    if (i == 0u) {
        unsigned wall = 0u, open = 0u, unk = 0u;
        for (uint8_t r = 0u; r < rows; ++r) {  // each cell's E and N edges + the west and south boundary
            for (uint8_t c = 0u; c < cols; ++c) {
                for (uint8_t side = 0u; side < 4u; ++side) {
                    if ((side == 2u && c > 0u) || (side == 3u && r > 0u)) continue;
                    const perception::edge_vote v = s_mz_ev.state(c, r, side);
                    if (v == perception::edge_vote::wall) ++wall;
                    else if (v == perception::edge_vote::open) ++open;
                    else ++unk;
                }
            }
        }
        std::snprintf(line, sizeof(line), "mz edges wall %u open %u unk %u pings %" PRIu32, wall, open, unk,
                      s_mz_pings);
    } else if (i == 1u) {
        float px = 0.0f, py = 0.0f;
        const bool m = s_mz_ev.measured_pitch(px, py);
        std::snprintf(line, sizeof(line), "mz pitch x %.1f y %.1f mm%s", px * 1000.0f, py * 1000.0f,
                      m ? "" : " (lock: not measured yet)");
    } else if (i == 2u || i == 3u || i == 4u || i == 5u) {
        const bool xs = i < 4u;
        const uint8_t n = xs ? cols + 1u : rows + 1u;
        const uint8_t from = (i == 2u || i == 4u) ? 0u : 5u;
        int len = std::snprintf(line, sizeof(line), "mz %s%u", xs ? "x" : "y", from);
        for (uint8_t k = from; k < n && k < from + 5u; ++k) {
            const float v = xs ? s_mz_ev.line_x(k) : s_mz_ev.line_y(k);
            len += std::snprintf(line + len, sizeof(line) - len, " %d", static_cast<int>(std::lround(v * 1000.0f)));
        }
        if (from >= n) return true;  // x has 5 lines only
    } else if (i == 6u || i == 7u) {
        const bool xs = i == 6u;
        const uint8_t n = xs ? cols + 1u : rows + 1u;
        int len = std::snprintf(line, sizeof(line), "mz hits %s", xs ? "x" : "y");
        for (uint8_t k = 0u; k < n; ++k) {
            const unsigned h = static_cast<unsigned>(xs ? s_mz_ev.line_hits_x(k) : s_mz_ev.line_hits_y(k));
            len += std::snprintf(line + len, sizeof(line) - len, " %u", h);
        }
    } else {
        const uint8_t j = i - 8u;  // 0 .. 2 * rows
        if (j > 2u * rows) return false;
        const uint8_t k = static_cast<uint8_t>(rows - j / 2u);  // horizontal line k, then row k - 1
        if ((j % 2u) == 0u) {
            int len = std::snprintf(line, sizeof(line), "h%u +", k);
            for (uint8_t c = 0u; c < cols; ++c) {
                // horizontal line k is the south side of row k (or the north side of row rows-1 at the top)
                const perception::edge_vote v = (k < rows) ? s_mz_ev.state(c, k, 3u) : s_mz_ev.state(c, k - 1u, 1u);
                const char e = mz_edge_char(v, '-');
                len += std::snprintf(line + len, sizeof(line) - len, "%c%c+", e, e);
            }
        } else {
            const uint8_t r = k - 1u;
            core::pose p{};
            uint8_t rc = 0xFFu, rr = 0xFFu;
            if (s_hist.newest(p)) (void)s_mz_ev.cell_of(p.x_m, p.y_m, rc, rr);
            int len = std::snprintf(line, sizeof(line), "r%u %c", r, mz_edge_char(s_mz_ev.state(0u, r, 2u), '|'));
            for (uint8_t c = 0u; c < cols; ++c) {
                const bool here = c == rc && r == rr;
                len += std::snprintf(line + len, sizeof(line) - len, "%s%c", here ? "()" : "  ",
                                     mz_edge_char(s_mz_ev.state(c, r, 0u), '|'));
            }
        }
    }
    mz_text(now_us, line);
    return true;
}
}  // namespace

bool percept_maze_alloc() {
    s_mz_work = static_cast<perception::maze_lock_work*>(
        heap_caps_malloc(sizeof(perception::maze_lock_work), MALLOC_CAP_SPIRAM));
    return s_mz_work != nullptr;
}

void percept_maze_sector(uint64_t now_us, const core::lidar_sector& sec, uint8_t seq) {
    if (s_mz == mz_state::idle) return;
    core::pose p{};
    if (!s_hist.newest(p)) return;  // none yet, or CTRL just reset the pose
    const auto& lp = geometry::lidar_pose;
    const float c = std::cos(p.angle_rad);
    const float s = std::sin(p.angle_rad);
    const float lx = p.x_m + c * lp.x_m - s * lp.y_m;
    const float ly = p.y_m + s * lp.x_m + c * lp.y_m;
    const bool in_band = sec.rpm >= tuning::lidar_rpm_min_ok && sec.rpm <= tuning::lidar_rpm_max_ok;
    if (s_mz == mz_state::collect && in_band && s_mz_collect_from_us == 0ull) s_mz_collect_from_us = now_us;
    const bool collect = s_mz == mz_state::collect && s_mz_collect_from_us != 0ull && s_loc_x != nullptr;
    // Beams use the newest pose (no per-point time yet): fine standing or driving straight (~2 mm at 0.12 m/s),
    // not while spinning (0.6 rad/s = ~1 deg in the LiDAR's 18 ms point delay: 9 mm at 0.5 m).
    const bool vote = s_mz == mz_state::voting && in_band && std::fabs(p.turn_rate_radps) < k_mz_vote_max_turn_radps;

    core::telem_lidar_points rec[2]{};
    for (size_t k = 0u; k < 2u; ++k) {
        rec[k].sector_seq = seq;
        rec[k].tag = (k == 0u) ? 0u : 251u;
        rec[k].t_us = static_cast<uint32_t>(sec.end_time_us);
    }
    for (size_t i = 0u; i < sec.point_count && i < tuning::max_sector_points; ++i) {
        const float r = sec.range_m[i];
        const bool valid = (sec.flags[i] & 0x01u) != 0u && std::isfinite(r) && r >= tuning::lidar_min_range_m &&
                           r <= tuning::lidar_max_range_m;
        const float wa = p.angle_rad + sec.angle_rad[i];
        if (vote) s_mz_ev.add_beam(lx, ly, wa, r, valid);
        if (!valid || r > k_mz_show_m) continue;
        const float hx = lx + r * std::cos(wa);
        const float hy = ly + r * std::sin(wa);
        const bool used = r <= tuning::maze_lidar_max_m;
        const bool in_area = hx >= k_mz_x_min && hx <= k_mz_x_max && hy >= k_mz_y_min && hy <= k_mz_y_max;
        if (collect && used && in_area && s_mz_n < perception::maze_lock_work::k_points && s_mz_n < k_loc_points) {
            s_loc_x[s_mz_n] = hx;
            s_loc_y[s_mz_n] = hy;
            ++s_mz_n;
        }
        core::telem_lidar_points& rr = rec[used ? 0u : 1u];
        rr.xy_mm[2u * rr.count] = static_cast<int16_t>(std::lround(hx * 1000.0f));
        rr.xy_mm[2u * rr.count + 1u] = static_cast<int16_t>(std::lround(hy * 1000.0f));
        if (++rr.count == 10u) {
            (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_points, &rr, sizeof(rr));
            rr.count = 0u;
        }
    }
    for (size_t k = 0u; k < 2u; ++k) {
        if (rec[k].count > 0u) {
            (void)s_ch_percept.push(now_us, core::telem_record_type::lidar_points, &rec[k], sizeof(rec[k]));
        }
    }
}

void percept_maze_ping(uint64_t now_us, const sonar_ping& ping) {
    (void)now_us;
    if (s_mz != mz_state::voting) return;
    const core::sonar_sample& smp = ping.smp;
    const bool front = smp.sensor_id == k_sonar_front;
    if (!front && smp.sensor_id != k_sonar_left && smp.sensor_id != k_sonar_right) return;
    if (smp.status != core::sample_status::ok && !smp.no_echo) return;
    // Near a grid axis only (the robot is square to the maze after the lock).
    const float q = core::wrap_angle_rad(ping.axis_rad - core::k_half_pi * std::round(ping.axis_rad / core::k_half_pi));
    if (std::fabs(q) > k_mz_axis_tol_rad) return;
    const bool echo = smp.status == core::sample_status::ok && !smp.no_echo;
    if (front) {  // open votes only, from echoes (a wall-sized echo may be the next row's wall or a wall end)
        if (echo) s_mz_ev.add_front_ping(ping.sx_m, ping.sy_m, ping.axis_rad, smp.range_m + tuning::maze_sonar_bias_m);
        return;
    }
    s_mz_ev.add_side_ping(ping.sx_m, ping.sy_m, ping.axis_rad, echo ? smp.range_m + tuning::maze_sonar_bias_m : 0.0f,
                          echo);
    ++s_mz_pings;
}

void percept_maze_tick(uint64_t now_us) {
    if (!s_maze_on.load()) {
        s_mz = mz_state::idle;
        s_mz_report_line = 0xFFu;
        return;
    }
    const uint32_t req = s_maze_lock_req.load();
    if (req != s_mz_req_seen) {  // (re)lock: collect again
        s_mz_req_seen = req;
        s_mz = mz_state::collect;
        s_mz_tries = 0u;
        s_mz_collect_from_us = 0ull;
        s_mz_n = 0u;
        s_mz_pings = 0u;
    }
    if (s_mz == mz_state::collect && s_mz_collect_from_us != 0ull && now_us - s_mz_collect_from_us >= k_mz_collect_us) {
        mz_fit(now_us);
    }
    if (s_mz == mz_state::wait_apply && s_maze_applied.load() == s_mz_seq) {
        s_mz_ev.reset(s_mz_grid);
        s_mz = mz_state::voting;
        s_mz_last_cells_us = 0ull;
        s_mz_visited = 0u;
    }
    if (s_mz == mz_state::voting && now_us - s_mz_last_view_us >= k_mz_view_period_us) {
        s_mz_last_view_us = now_us;
        mz_mark_visited();
        mz_send_view();
    }
    if (s_mz == mz_state::voting && now_us - s_mz_last_cells_us >= k_mz_cells_period_us) {
        s_mz_last_cells_us = now_us;
        mz_send_cells(now_us);
    }
    const uint32_t rep = s_maze_report_req.load();
    if (rep != s_mz_report_seen) {
        s_mz_report_seen = rep;
        if (s_mz == mz_state::voting) {
            s_mz_report_line = 0u;
        } else {
            mz_text(now_us, "mz: no lock yet");
        }
    }
    for (uint8_t k = 0u; k < k_mz_report_lines_per_tick && s_mz_report_line != 0xFFu; ++k) {
        if (!mz_report_line(now_us, s_mz_report_line)) {
            s_mz_report_line = 0xFFu;
        } else {
            ++s_mz_report_line;
        }
    }
}

}  // namespace perabot::app
