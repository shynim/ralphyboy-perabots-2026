// PLAN's map work: its state, the planning map (sure cells + no-go marks, no cube completion in v2), turn clearance,
// the escape search and the plan / marks / map records for the dashboard.
#include <cmath>
#include <cstring>

#include "esp_heap_caps.h"
#include "plan_internal.h"

namespace perabot::app {

core::map_snapshot* s_comp_p = nullptr;         // PLAN only: the snapshot with completed cubes (PSRAM)
core::map_snapshot* s_inf_p = nullptr;          // PLAN only: inflated (PSRAM)
core::map_snapshot* s_cubes_p = nullptr;        // PLAN only: completed, without the wall band (PSRAM)
uint8_t* s_clear_p = nullptr;                   // PLAN only: clearance from the margin, thirds of a cell (PSRAM)
uint8_t* s_show_p = nullptr;                    // PLAN only: the map as the dashboard shows it (PSRAM)
plan_msg* s_plan_p = nullptr;                   // PLAN only: the path it last sent (PSRAM)
planning::astar_result s_astar;                 // PLAN only
float s_in_x[tuning::max_path_points + 2u];     // PLAN only: robot + A* cells + approach point
float s_in_y[tuning::max_path_points + 2u];
core::pose s_start_fix{};                       // PLAN only: for the marks
bool s_have_fix = false;
perception::cube_box s_trusted[k_max_trusted];  // PLAN only: completed cubes, kept for the whole run
size_t s_n_trusted = 0u;
float s_nogo_x[k_max_nogo];                     // PLAN only: where the robot got stuck (oldest first)
float s_nogo_y[k_max_nogo];
size_t s_n_nogo = 0u;
float s_tblock_x[k_max_turn_blocks];           // PLAN only: corners too tight to turn at (one make_plan call)
float s_tblock_y[k_max_turn_blocks];
size_t s_n_tblock = 0u;
uint8_t s_relax = 0u;                           // PLAN only: plans failed in a row (0..2) -> smaller margins
uint8_t s_plan_relax = 0u;                      // PLAN only: the level the current plan was made with
float s_esc_x[k_escape_points];                 // PLAN only: obstacle points for plan_escape
float s_esc_y[k_escape_points];

bool plan_alloc_buffers() {
    s_comp_p = static_cast<core::map_snapshot*>(heap_caps_malloc(sizeof(core::map_snapshot), MALLOC_CAP_SPIRAM));
    s_inf_p = static_cast<core::map_snapshot*>(heap_caps_malloc(sizeof(core::map_snapshot), MALLOC_CAP_SPIRAM));
    s_cubes_p = static_cast<core::map_snapshot*>(heap_caps_malloc(sizeof(core::map_snapshot), MALLOC_CAP_SPIRAM));
    s_show_p = static_cast<uint8_t*>(heap_caps_malloc(tuning::max_grid_cells, MALLOC_CAP_SPIRAM));
    s_clear_p = static_cast<uint8_t*>(heap_caps_malloc(tuning::max_grid_cells, MALLOC_CAP_SPIRAM));
    s_plan_p = static_cast<plan_msg*>(heap_caps_malloc(sizeof(plan_msg), MALLOC_CAP_SPIRAM));
    const bool maze_ok = plan_maze_alloc();
    return maze_ok && s_comp_p != nullptr && s_inf_p != nullptr && s_cubes_p != nullptr && s_show_p != nullptr &&
           s_clear_p != nullptr && s_plan_p != nullptr;
}

// The plan as points (type 14, tag 255), in path order; t_us = index of the record's first point.
void send_plan(uint64_t now_us, const plan_msg& p) {
    core::telem_lidar_points rec{};
    rec.sector_seq = static_cast<uint8_t>(p.seq);
    rec.tag = 255u;
    for (uint16_t i = 0u; i < p.n; ++i) {
        if (rec.count == 0u) rec.t_us = i;
        rec.xy_mm[2u * rec.count] = static_cast<int16_t>(std::lround(p.x_m[i] * 1000.0f));
        rec.xy_mm[2u * rec.count + 1u] = static_cast<int16_t>(std::lround(p.y_m[i] * 1000.0f));
        if (++rec.count == 10u) {
            (void)s_ch_plan.push(now_us, core::telem_record_type::lidar_points, &rec, sizeof(rec));
            rec.count = 0u;
        }
    }
    if (rec.count > 0u) (void)s_ch_plan.push(now_us, core::telem_record_type::lidar_points, &rec, sizeof(rec));
}

// Trial 1 marks (type 14, tag 254): the start fix and its heading, the approach point, the goal.
void send_marks(uint64_t now_us) {
    if (!s_have_fix) return;
    const float pts[4][2] = {{s_start_fix.x_m, s_start_fix.y_m},
                             {s_start_fix.x_m + 0.05f * std::cos(s_start_fix.angle_rad),
                              s_start_fix.y_m + 0.05f * std::sin(s_start_fix.angle_rad)},
                             {k_approach_x_m, k_goal_y_m},
                             {k_goal_x_m, k_goal_y_m}};
    core::telem_lidar_points rec{};
    rec.tag = 254u;
    rec.count = 4u;
    for (uint16_t i = 0u; i < 4u; ++i) {
        rec.xy_mm[2u * i] = static_cast<int16_t>(std::lround(pts[i][0] * 1000.0f));
        rec.xy_mm[2u * i + 1u] = static_cast<int16_t>(std::lround(pts[i][1] * 1000.0f));
    }
    (void)s_ch_plan.push(now_us, core::telem_record_type::lidar_points, &rec, sizeof(rec));
}

// The map as the robot plans on it (type 47): layer 0 = the cells (LiDAR and placed sonar points are occupied, no-go
// marks unconfirmed), layer 2 = the no-cross area (obstacles + walls inflated by the plan's margin: the robot's
// centre stays out of it; the dashboard draws its outline). s_comp_p must hold complete(snap).
void send_map(uint64_t now_us, const core::map_snapshot& snap) {
    const size_t total = static_cast<size_t>(snap.cols) * snap.rows;
    for (size_t i = 0u; i < total; ++i) s_show_p[i] = s_comp_p->grid[i];
    core::telem_map_grid rec{};
    for (uint16_t chunk = 0u;
         core::telem_fill_map_grid(s_show_p, snap.cols, snap.rows, snap.cell_size_m, snap.origin_x_m, snap.origin_y_m,
                                   1u, static_cast<uint16_t>(snap.seq), chunk, rec);
         ++chunk) {
        (void)s_ch_plan.push(now_us, core::telem_record_type::map_grid, &rec, sizeof(rec));
    }
    perception::inflate_occupancy(*s_comp_p, *s_inf_p, k_inflation_m[s_plan_relax]);
    const uint8_t occ = static_cast<uint8_t>(perception::cell_state::cell_occupied);
    const uint8_t unc = static_cast<uint8_t>(perception::cell_state::cell_unconfirmed);
    for (size_t i = 0u; i < total; ++i) s_show_p[i] = (s_inf_p->grid[i] == occ || s_inf_p->grid[i] == unc) ? 1u : 0u;
    for (uint16_t chunk = 0u;
         core::telem_fill_map_grid(s_show_p, snap.cols, snap.rows, snap.cell_size_m, snap.origin_x_m, snap.origin_y_m,
                                   1u, static_cast<uint16_t>(snap.seq), chunk, rec, 2u);
         ++chunk) {
        (void)s_ch_plan.push(now_us, core::telem_record_type::map_grid, &rec, sizeof(rec));
    }
}

// Trial 1 v2: no cube completion (only cells the sensors are sure of); the no-go marks are stamped in. Also the copy
// without the walls' border band for turn checks (the walls themselves are checked exactly in turn_clearance_m).
void complete(const core::map_snapshot& snap, const core::pose& robot) {
    (void)robot;
    *s_comp_p = snap;
    stamp_nogo(*s_comp_p);
    *s_cubes_p = snap;
    for (int r = 0; r < s_cubes_p->rows; ++r) {
        for (int c = 0; c < s_cubes_p->cols; ++c) {
            if (c < 2 || r < 2 || c >= s_cubes_p->cols - 2 || r >= s_cubes_p->rows - 2) {
                s_cubes_p->grid[static_cast<size_t>(r) * s_cubes_p->cols + c] =
                    static_cast<uint8_t>(perception::cell_state::cell_free);
            }
        }
    }
}

// Room for a turn on the spot at (x, y): the mapped cubes (s_cubes_p, after complete) and the field's walls, the
// door being a gap in the right wall (its jambs count).
float turn_clearance_m(float x, float y) {
    namespace g = geometry;
    float d = planning::obstacle_clearance_m(*s_cubes_p, x, y, 0.3f);
    d = std::fmin(d, std::fmin(x, y));
    d = std::fmin(d, g::trial1_field_length_m - y);
    if (y > g::trial1_door_y0_m && y < g::trial1_door_y1_m) {
        const float dx = g::trial1_field_width_m - x;
        d = std::fmin(d, std::fmin(std::hypot(dx, y - g::trial1_door_y0_m), std::hypot(dx, g::trial1_door_y1_m - y)));
    } else {
        d = std::fmin(d, g::trial1_field_width_m - x);
    }
    return d;
}

namespace {
void stamp_disc(core::map_snapshot& m, float cx, float cy, float rad) {
    for (int r = 0; r < m.rows; ++r) {
        const float y = m.origin_y_m + (static_cast<float>(r) + 0.5f) * m.cell_size_m;
        if (std::fabs(y - cy) > rad) continue;
        for (int c = 0; c < m.cols; ++c) {
            const float x = m.origin_x_m + (static_cast<float>(c) + 0.5f) * m.cell_size_m;
            uint8_t& cell = m.grid[static_cast<size_t>(r) * m.cols + c];
            if (std::hypot(x - cx, y - cy) <= rad && cell != static_cast<uint8_t>(perception::cell_state::cell_occupied)) {
                cell = static_cast<uint8_t>(perception::cell_state::cell_unconfirmed);
            }
        }
    }
}
}  // namespace

// The no-go marks and the turn blocks into the completed map (as cell_unconfirmed: obstacles to A*, not cubes). Not
// in s_cubes_p: they are not physical, so turn checks ignore them.
void stamp_nogo(core::map_snapshot& m) {
    for (size_t k = 0u; k < s_n_nogo; ++k) stamp_disc(m, s_nogo_x[k], s_nogo_y[k], k_nogo_radius_m);
    for (size_t k = 0u; k < s_n_tblock; ++k) stamp_disc(m, s_tblock_x[k], s_tblock_y[k], k_turn_block_radius_m);
}

void drop_oldest_nogo() {
    if (s_n_nogo == 0u) return;
    for (size_t k = 1u; k < s_n_nogo; ++k) {
        s_nogo_x[k - 1u] = s_nogo_x[k];
        s_nogo_y[k - 1u] = s_nogo_y[k];
    }
    --s_n_nogo;
}

// A way to a spot where a full turn is clear: the completed map (kept cubes, walls) and the fresh, agreeing sonar
// echoes (the beam's centre and edges, as points) near the robot.
planning::escape_plan find_escape(const core::map_snapshot& snap, const core::pose& pose, float max_back_m) {
    complete(snap, pose);
    uint16_t n = planning::gather_obstacle_points(*s_comp_p, pose.x_m, pose.y_m, 0.45f, s_esc_x, s_esc_y,
                                                  k_escape_points);
    const uint32_t now_ms = static_cast<uint32_t>(s_clock.now_us() / 1000ull);
    for (uint8_t id = 0u; id < k_sonars; ++id) {
        const uint32_t mm = s_sonar_mm[id].load();
        if (mm == 0u || mm > 350u || now_ms - s_sonar_ms[id].load() > 400u || s_sonar_streak[id].load() < 2u) continue;
        const auto& sp = geometry::sonar_poses[id];
        const float c = std::cos(pose.angle_rad);
        const float s = std::sin(pose.angle_rad);
        const float sx = pose.x_m + c * sp.x_m - s * sp.y_m;
        const float sy = pose.y_m + s * sp.x_m + c * sp.y_m;
        const float r = static_cast<float>(mm) * 0.001f;
        for (int k = -2; k <= 2 && n < k_escape_points; ++k) {
            // The echo's face can be anywhere in the hearing cone (calibration B: +-42 deg).
            const float a = pose.angle_rad + sp.yaw_rad + 0.5f * static_cast<float>(k) * tuning::sonar_hear_half_rad;
            s_esc_x[n] = sx + r * std::cos(a);
            s_esc_y[n] = sy + r * std::sin(a);
            ++n;
        }
    }
    planning::escape_params prm{};
    prm.max_back_m = max_back_m;
    return planning::plan_escape(pose, s_esc_x, s_esc_y, n, prm);
}
}  // namespace perabot::app
