// PLAN's map work: its state, cube completion (kept cubes), turn clearance, no-go marks, the escape search and the
// plan / marks / map records for the dashboard.
#include <cmath>
#include <cstring>

#include "esp_heap_caps.h"
#include "plan_internal.h"

namespace perabot::app {

core::map_snapshot* s_comp_p = nullptr;         // PLAN only: the snapshot with completed cubes (PSRAM)
core::map_snapshot* s_inf_p = nullptr;          // PLAN only: inflated (PSRAM)
core::map_snapshot* s_cubes_p = nullptr;        // PLAN only: completed, without the wall band (PSRAM)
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
uint8_t s_relax = 0u;                           // PLAN only: plans failed in a row (0..2) -> smaller margins
uint8_t s_plan_relax = 0u;                      // PLAN only: the level the current plan was made with
float s_esc_x[k_escape_points];                 // PLAN only: obstacle points for plan_escape
float s_esc_y[k_escape_points];

bool plan_alloc_buffers() {
    s_comp_p = static_cast<core::map_snapshot*>(heap_caps_malloc(sizeof(core::map_snapshot), MALLOC_CAP_SPIRAM));
    s_inf_p = static_cast<core::map_snapshot*>(heap_caps_malloc(sizeof(core::map_snapshot), MALLOC_CAP_SPIRAM));
    s_cubes_p = static_cast<core::map_snapshot*>(heap_caps_malloc(sizeof(core::map_snapshot), MALLOC_CAP_SPIRAM));
    s_show_p = static_cast<uint8_t*>(heap_caps_malloc(tuning::max_grid_cells, MALLOC_CAP_SPIRAM));
    s_plan_p = static_cast<plan_msg*>(heap_caps_malloc(sizeof(plan_msg), MALLOC_CAP_SPIRAM));
    return s_comp_p != nullptr && s_inf_p != nullptr && s_cubes_p != nullptr && s_show_p != nullptr &&
           s_plan_p != nullptr;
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

// The map as the robot plans on it (type 47): LiDAR cells 2, cells added by cube completion or seen only by the
// sonars 3. s_comp_p must hold the completion of `snap`.
void send_map(uint64_t now_us, const core::map_snapshot& snap) {
    const size_t total = static_cast<size_t>(snap.cols) * snap.rows;
    for (size_t i = 0u; i < total; ++i) {
        const uint8_t raw = snap.grid[i];
        const bool grown = s_comp_p->grid[i] == static_cast<uint8_t>(perception::cell_state::cell_occupied) &&
                           raw != static_cast<uint8_t>(perception::cell_state::cell_occupied);
        s_show_p[i] = grown ? static_cast<uint8_t>(perception::cell_state::cell_unconfirmed) : raw;
    }
    core::telem_map_grid rec{};
    for (uint16_t chunk = 0u;
         core::telem_fill_map_grid(s_show_p, snap.cols, snap.rows, snap.cell_size_m, snap.origin_x_m, snap.origin_y_m,
                                   1u, static_cast<uint16_t>(snap.seq), chunk, rec);
         ++chunk) {
        (void)s_ch_plan.push(now_us, core::telem_record_type::map_grid, &rec, sizeof(rec));
    }
}

bool boxes_overlap(const perception::cube_box& a, const perception::cube_box& b) {
    return a.c0 <= b.c1 && b.c0 <= a.c1 && a.r0 <= b.r1 && b.r0 <= a.r1;
}

// Completes the snapshot's cubes (straight face seen only), keeps every new box for the rest of the run and stamps
// all kept boxes in again (a later view may lose a face; a kept cube never goes away).
void complete(const core::map_snapshot& snap, const core::pose& robot) {
    const perception::cube_complete_view view{robot.x_m, robot.y_m, k_robot_free_radius_m};
    perception::cube_box fresh[k_max_trusted];
    perception::cube_complete_opts opts{};
    opts.require_face = true;
    opts.boxes = fresh;
    opts.max_boxes = static_cast<uint16_t>(k_max_trusted);
    const perception::cube_complete_stats st =
        perception::complete_cubes(snap, *s_comp_p, geometry::trial1_cube_size_m, &view, &opts);
    for (uint16_t i = 0u; i < st.boxes; ++i) {
        bool known = false;
        for (size_t k = 0u; k < s_n_trusted && !known; ++k) known = boxes_overlap(fresh[i], s_trusted[k]);
        if (!known && s_n_trusted < k_max_trusted) s_trusted[s_n_trusted++] = fresh[i];
    }
    for (size_t k = 0u; k < s_n_trusted; ++k) {
        const perception::cube_box& b = s_trusted[k];
        for (int r = b.r0; r <= b.r1; ++r) {
            for (int c = b.c0; c <= b.c1; ++c) {
                if (c >= 0 && r >= 0 && c < s_comp_p->cols && r < s_comp_p->rows) {
                    s_comp_p->grid[static_cast<size_t>(r) * s_comp_p->cols + c] =
                        static_cast<uint8_t>(perception::cell_state::cell_occupied);
                }
            }
        }
    }
    // Cubes only: the walls' cells reach up to a cell inside the true wall line, so turns are checked against
    // the walls themselves (turn_clearance_m) and against this map without its two-cell border band.
    *s_cubes_p = *s_comp_p;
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

// The no-go marks into the completed map (as cell_unconfirmed: obstacles to A*, not cubes). Not in s_cubes_p: they
// are not physical, so turn checks ignore them.
void stamp_nogo(core::map_snapshot& m) {
    for (size_t k = 0u; k < s_n_nogo; ++k) {
        for (int r = 0; r < m.rows; ++r) {
            const float y = m.origin_y_m + (static_cast<float>(r) + 0.5f) * m.cell_size_m;
            if (std::fabs(y - s_nogo_y[k]) > k_nogo_radius_m) continue;
            for (int c = 0; c < m.cols; ++c) {
                const float x = m.origin_x_m + (static_cast<float>(c) + 0.5f) * m.cell_size_m;
                uint8_t& cell = m.grid[static_cast<size_t>(r) * m.cols + c];
                if (std::hypot(x - s_nogo_x[k], y - s_nogo_y[k]) <= k_nogo_radius_m &&
                    cell != static_cast<uint8_t>(perception::cell_state::cell_occupied)) {
                    cell = static_cast<uint8_t>(perception::cell_state::cell_unconfirmed);
                }
            }
        }
    }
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
            const float a = pose.angle_rad + sp.yaw_rad + 0.5f * static_cast<float>(k) * tuning::sonar_half_beam_rad;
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
