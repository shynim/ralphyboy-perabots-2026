#include "astar.h"

#include <cmath>
#include <cstring>

#include "units.h"

namespace perabot::planning {

namespace {

enum class grid_cell_code : uint8_t {
    unknown = 0,
    free = 1,
    occupied = 2
};

inline bool world_to_grid(const core::map_snapshot& grid,
                          float x_m,
                          float y_m,
                          int& out_c,
                          int& out_r) {
    if (grid.cell_size_m <= 0.0f || grid.cols == 0u || grid.rows == 0u) {
        return false;
    }
    const float fx = (x_m - grid.origin_x_m) / grid.cell_size_m;
    const float fy = (y_m - grid.origin_y_m) / grid.cell_size_m;
    if (!std::isfinite(fx) || !std::isfinite(fy) || fx < 0.0f || fy < 0.0f) {
        return false;
    }
    const int c = static_cast<int>(std::floor(fx));
    const int r = static_cast<int>(std::floor(fy));
    if (c < 0 || r < 0 || c >= static_cast<int>(grid.cols) || r >= static_cast<int>(grid.rows)) {
        return false;
    }
    out_c = c;
    out_r = r;
    return true;
}

inline void grid_to_world(const core::map_snapshot& grid,
                          int c,
                          int r,
                          float& out_x_m,
                          float& out_y_m) {
    out_x_m = grid.origin_x_m + (static_cast<float>(c) + 0.5f) * grid.cell_size_m;
    out_y_m = grid.origin_y_m + (static_cast<float>(r) + 0.5f) * grid.cell_size_m;
}

inline bool is_blocked(const core::map_snapshot& grid, int c, int r) {
    const size_t idx = static_cast<size_t>(r) * static_cast<size_t>(grid.cols) + static_cast<size_t>(c);
    // 3 = occupied but seen only by the ultrasonics (cell_unconfirmed): an obstacle all the same.
    return grid.grid[idx] == static_cast<uint8_t>(grid_cell_code::occupied) || grid.grid[idx] == 3u;
}

// Keep-away cost factor of a cell (0 when off or far enough from the margin).
inline float keep_extra(const core::map_snapshot& grid, const keep_away* keep, size_t idx) {
    if (keep == nullptr || keep->clear_thirds == nullptr || keep->comfort_m <= 0.0f) return 0.0f;
    // The first free cell is one cell (3 thirds) from the margin: full weight there.
    const float beyond_m = (static_cast<float>(keep->clear_thirds[idx]) / 3.0f - 1.0f) * grid.cell_size_m;
    const float f = 1.0f - beyond_m / keep->comfort_m;
    return (f > 0.0f) ? keep->weight * (f > 1.0f ? 1.0f : f) : 0.0f;
}

inline float step_cost(const core::map_snapshot& grid, int c, int r, float move_dist, float penalty,
                       const keep_away* keep) {
    const size_t idx = static_cast<size_t>(r) * static_cast<size_t>(grid.cols) + static_cast<size_t>(c);
    const uint8_t state = grid.grid[idx];
    const float unknown_penalty = (state == static_cast<uint8_t>(grid_cell_code::unknown)) ? penalty : 0.0f;
    return move_dist * (1.0f + unknown_penalty + keep_extra(grid, keep, idx));
}

inline float octile_heuristic(int c0, int r0, int c1, int r1) {
    const int dx = std::abs(c1 - c0);
    const int dy = std::abs(r1 - r0);
    const int diag = (dx < dy) ? dx : dy;
    const int straight = (dx > dy) ? (dx - dy) : (dy - dx);
    return static_cast<float>(straight) + 1.41421356f * static_cast<float>(diag);
}

}  // namespace

astar_result plan_astar_bounded(const core::map_snapshot& inflated_grid,
                              float start_x_m,
                              float start_y_m,
                              float goal_x_m,
                              float goal_y_m,
                              uint32_t max_expanded_nodes,
                              float unknown_penalty,
                              const keep_away* keep) {
    astar_result result{};
    result.found = false;
    result.exhausted_budget = false;
    result.path_len = 0u;

    const size_t total_cells =
        static_cast<size_t>(inflated_grid.cols) * static_cast<size_t>(inflated_grid.rows);
    if (inflated_grid.cell_size_m <= 0.0f || inflated_grid.cols == 0u || inflated_grid.rows == 0u ||
        total_cells == 0u || total_cells > config::tuning::max_grid_cells || max_expanded_nodes == 0u) {
        return result;
    }

    int start_c = 0;
    int start_r = 0;
    int goal_c = 0;
    int goal_r = 0;
    if (!world_to_grid(inflated_grid, start_x_m, start_y_m, start_c, start_r) ||
        !world_to_grid(inflated_grid, goal_x_m, goal_y_m, goal_c, goal_r)) {
        return result;
    }

    if (is_blocked(inflated_grid, start_c, start_r) || is_blocked(inflated_grid, goal_c, goal_r)) {
        return result;
    }

    static float g_score[config::tuning::max_grid_cells];
    // int16: 10 KB less internal RAM than int (Trial 1 grid 4950 cells).
    static_assert(config::tuning::max_grid_cells <= 32767u, "came_from holds cell indices in int16_t");
    static int16_t came_from[config::tuning::max_grid_cells];
    static uint8_t state_flags[config::tuning::max_grid_cells];  // 0=unvisited, 1=open, 2=closed

    constexpr float k_inf = 1e30f;
    for (size_t i = 0u; i < total_cells; ++i) {
        g_score[i] = k_inf;
        came_from[i] = -1;
        state_flags[i] = 0u;
    }

    const int cols = static_cast<int>(inflated_grid.cols);
    const int rows = static_cast<int>(inflated_grid.rows);
    const int start_idx = start_r * cols + start_c;
    const int goal_idx = goal_r * cols + goal_c;

    g_score[start_idx] = 0.0f;
    state_flags[start_idx] = 1u;

    static const int dc[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int dr[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    static const float d_cost[8] = {1.0f, 1.0f, 1.0f, 1.0f,
                                    1.41421356f, 1.41421356f, 1.41421356f, 1.41421356f};

    uint32_t expanded = 0u;
    bool reached = false;

    while (true) {
        int best_idx = -1;
        float best_f = k_inf;
        for (size_t i = 0u; i < total_cells; ++i) {
            if (state_flags[i] != 1u) {
                continue;
            }
            const int cur_c = static_cast<int>(i) % cols;
            const int cur_r = static_cast<int>(i) / cols;
            const float f = g_score[i] + octile_heuristic(cur_c, cur_r, goal_c, goal_r);
            if (f < best_f) {
                best_f = f;
                best_idx = static_cast<int>(i);
            }
        }

        if (best_idx < 0) {
            break;
        }

        if (best_idx == goal_idx) {
            reached = true;
            break;
        }

        if (expanded >= max_expanded_nodes) {
            result.exhausted_budget = true;
            return result;
        }

        state_flags[best_idx] = 2u;
        ++expanded;

        const int cur_c = best_idx % cols;
        const int cur_r = best_idx / cols;
        const float cur_g = g_score[best_idx];

        for (int dir = 0; dir < 8; ++dir) {
            const int nc = cur_c + dc[dir];
            const int nr = cur_r + dr[dir];
            if (nc < 0 || nr < 0 || nc >= cols || nr >= rows) {
                continue;
            }
            if (is_blocked(inflated_grid, nc, nr)) {
                continue;
            }
            if (dc[dir] != 0 && dr[dir] != 0) {
                if (is_blocked(inflated_grid, cur_c + dc[dir], cur_r) ||
                    is_blocked(inflated_grid, cur_c, cur_r + dr[dir])) {
                    continue;
                }
            }

            const int n_idx = nr * cols + nc;
            if (state_flags[n_idx] == 2u) {
                continue;
            }

            const float tentative_g = cur_g + step_cost(inflated_grid, nc, nr, d_cost[dir], unknown_penalty, keep);
            if (tentative_g < g_score[n_idx]) {
                g_score[n_idx] = tentative_g;
                came_from[n_idx] = static_cast<int16_t>(best_idx);
                state_flags[n_idx] = 1u;
            }
        }
    }

    if (!reached) {
        return result;
    }

    static float rev_x[config::tuning::max_path_points];
    static float rev_y[config::tuning::max_path_points];
    uint16_t count = 0u;
    int trace = goal_idx;
    while (trace >= 0 && count < config::tuning::max_path_points) {
        const int tc = trace % cols;
        const int tr = trace / cols;
        grid_to_world(inflated_grid, tc, tr, rev_x[count], rev_y[count]);
        ++count;
        if (trace == start_idx) {
            break;
        }
        trace = came_from[trace];
    }

    if (trace != start_idx) {
        return result;  // longer than max_path_points: a cut path would not start at the robot, so no path
    }
    for (uint16_t i = 0u; i < count; ++i) {
        result.path_x[i] = rev_x[count - 1u - i];
        result.path_y[i] = rev_y[count - 1u - i];
    }
    result.path_len = count;
    result.found = (count > 0u);
    return result;
}

namespace {

// Straight segment free of occupied cells (sampled every quarter cell; off the map counts as blocked).
bool line_of_sight(const core::map_snapshot& grid, float x0, float y0, float x1, float y1) {
    const float len = std::hypot(x1 - x0, y1 - y0);
    const int steps = static_cast<int>(std::ceil(len / (0.25f * grid.cell_size_m))) + 1;
    for (int k = 0; k <= steps; ++k) {
        const float f = static_cast<float>(k) / static_cast<float>(steps);
        int c = 0;
        int r = 0;
        if (!world_to_grid(grid, x0 + f * (x1 - x0), y0 + f * (y1 - y0), c, r) || is_blocked(grid, c, r)) {
            return false;
        }
    }
    return true;
}

// Lowest clearance (thirds) on a straight segment, sampled every quarter cell; 0 if it leaves the map.
uint8_t segment_clearance(const core::map_snapshot& grid, const uint8_t* clear, float x0, float y0, float x1,
                          float y1) {
    const float len = std::hypot(x1 - x0, y1 - y0);
    const int steps = static_cast<int>(std::ceil(len / (0.25f * grid.cell_size_m))) + 1;
    uint8_t lo = 255u;
    for (int k = 0; k <= steps; ++k) {
        const float f = static_cast<float>(k) / static_cast<float>(steps);
        int c = 0;
        int r = 0;
        if (!world_to_grid(grid, x0 + f * (x1 - x0), y0 + f * (y1 - y0), c, r)) return 0u;
        const uint8_t v = clear[static_cast<size_t>(r) * grid.cols + c];
        if (v < lo) lo = v;
    }
    return lo;
}

uint8_t point_clearance(const core::map_snapshot& grid, const uint8_t* clear, float x, float y) {
    int c = 0;
    int r = 0;
    if (!world_to_grid(grid, x, y, c, r)) return 0u;
    return clear[static_cast<size_t>(r) * grid.cols + c];
}

}  // namespace

void compute_clearance(const core::map_snapshot& g, uint8_t* out) noexcept {
    const int cols = static_cast<int>(g.cols);
    const int rows = static_cast<int>(g.rows);
    if (out == nullptr || cols == 0 || rows == 0) return;
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) out[r * cols + c] = is_blocked(g, c, r) ? 0u : 255u;
    }
    auto relax = [&](int c, int r, int nc, int nr, int w) {
        if (nc < 0 || nr < 0 || nc >= cols || nr >= rows) return;
        const int v = out[nr * cols + nc] + w;
        if (v < out[r * cols + c]) out[r * cols + c] = static_cast<uint8_t>(v);
    };
    for (int r = 0; r < rows; ++r) {  // forward pass
        for (int c = 0; c < cols; ++c) {
            relax(c, r, c - 1, r, 3);
            relax(c, r, c - 1, r - 1, 4);
            relax(c, r, c, r - 1, 3);
            relax(c, r, c + 1, r - 1, 4);
        }
    }
    for (int r = rows - 1; r >= 0; --r) {  // backward pass
        for (int c = cols - 1; c >= 0; --c) {
            relax(c, r, c + 1, r, 3);
            relax(c, r, c + 1, r + 1, 4);
            relax(c, r, c, r + 1, 3);
            relax(c, r, c - 1, r + 1, 4);
        }
    }
}

float obstacle_clearance_m(const core::map_snapshot& obstacles, float x_m, float y_m, float cap_m,
                           float* near_x_m, float* near_y_m) {
    if (obstacles.cell_size_m <= 0.0f) {
        return cap_m;
    }
    const float cell = obstacles.cell_size_m;
    const float half = 0.5f * cell;
    const int reach = static_cast<int>(std::ceil(cap_m / cell)) + 1;
    const int c0 = static_cast<int>(std::floor((x_m - obstacles.origin_x_m) / cell));
    const int r0 = static_cast<int>(std::floor((y_m - obstacles.origin_y_m) / cell));
    float best = cap_m;
    for (int r = r0 - reach; r <= r0 + reach; ++r) {
        for (int c = c0 - reach; c <= c0 + reach; ++c) {
            if (c < 0 || r < 0 || c >= static_cast<int>(obstacles.cols) || r >= static_cast<int>(obstacles.rows) ||
                !is_blocked(obstacles, c, r)) {
                continue;
            }
            float cx = 0.0f;
            float cy = 0.0f;
            grid_to_world(obstacles, c, r, cx, cy);
            const float qx = std::fmin(std::fmax(x_m, cx - half), cx + half);  // nearest point of the cell
            const float qy = std::fmin(std::fmax(y_m, cy - half), cy + half);
            const float d = std::hypot(x_m - qx, y_m - qy);
            if (d < best) {
                best = d;
                if (near_x_m != nullptr) *near_x_m = qx;
                if (near_y_m != nullptr) *near_y_m = qy;
            }
        }
    }
    return best;
}

namespace {

float turn_at(const float* x, const float* y, uint16_t i) {
    const float h1 = std::atan2(y[i] - y[i - 1u], x[i] - x[i - 1u]);
    const float h2 = std::atan2(y[i + 1u] - y[i], x[i + 1u] - x[i]);
    return std::fabs(core::wrap_angle_rad(h2 - h1));
}

// Moves sharp corners of the kept points clear of the obstacles (see pivot_rule).
void clear_pivots(const core::map_snapshot& inflated_grid, const pivot_rule& rule, float* kx, float* ky, uint16_t nk) {
    constexpr float k_extra_m = 0.003f;
    constexpr int k_tries = 4;
    for (uint16_t i = 1u; i + 1u < nk; ++i) {
        if (turn_at(kx, ky, i) <= rule.sharp_rad) {
            continue;
        }
        float px = kx[i];
        float py = ky[i];
        for (int t = 0; t < k_tries; ++t) {
            float qx = px;
            float qy = py;
            const float cl = obstacle_clearance_m(*rule.obstacles, px, py, rule.radius_m + 0.05f, &qx, &qy);
            if (cl >= rule.radius_m) {
                break;
            }
            const float d = std::hypot(px - qx, py - qy);
            if (d < 1e-4f) {
                break;  // on an obstacle: no direction to move
            }
            px += (px - qx) / d * (rule.radius_m - cl + k_extra_m);
            py += (py - qy) / d * (rule.radius_m - cl + k_extra_m);
        }
        if (obstacle_clearance_m(*rule.obstacles, px, py, rule.radius_m + 0.05f) >= rule.radius_m &&
            line_of_sight(inflated_grid, kx[i - 1u], ky[i - 1u], px, py) &&
            line_of_sight(inflated_grid, px, py, kx[i + 1u], ky[i + 1u])) {
            kx[i] = px;
            ky[i] = py;
        }
    }
}

}  // namespace

uint16_t smooth_path(const core::map_snapshot& inflated_grid,
                     const float* in_x_m,
                     const float* in_y_m,
                     uint16_t n,
                     float step_m,
                     float* out_x_m,
                     float* out_y_m,
                     uint16_t max_out,
                     const pivot_rule* pivots,
                     const keep_away* away) {
    if (n == 0u || max_out == 0u || in_x_m == nullptr || in_y_m == nullptr) {
        return 0u;
    }
    static uint16_t keep[config::tuning::max_path_points];
    uint16_t nk = 0u;
    uint16_t i = 0u;
    keep[nk++] = 0u;
    while (i + 1u < n && nk < config::tuning::max_path_points) {
        uint16_t j = static_cast<uint16_t>(n - 1u);
        if (away != nullptr && away->clear_thirds != nullptr) {
            // The shortcut may not come nearer the margin than A*'s own points i..j did (capped at the comfort band;
            // one third of a cell of slack for the grid). need_from[k] = the lowest clearance of points i..k.
            const int comfort = 3 + static_cast<int>(std::lround(3.0f * away->comfort_m / inflated_grid.cell_size_m));
            static uint8_t need_from[config::tuning::max_path_points + 2u];
            int lo = comfort;
            for (uint16_t k = i; k < n && k < config::tuning::max_path_points + 2u; ++k) {
                const int v = point_clearance(inflated_grid, away->clear_thirds, in_x_m[k], in_y_m[k]);
                if (v < lo) lo = v;
                need_from[k] = static_cast<uint8_t>(lo);
            }
            while (j > i + 1u) {
                const int need = (j < config::tuning::max_path_points + 2u) ? need_from[j] : 0;
                const int got = segment_clearance(inflated_grid, away->clear_thirds, in_x_m[i], in_y_m[i], in_x_m[j],
                                                  in_y_m[j]);
                if (got + 1 >= need &&
                    line_of_sight(inflated_grid, in_x_m[i], in_y_m[i], in_x_m[j], in_y_m[j])) {
                    break;
                }
                --j;
            }
        } else {
            while (j > i + 1u && !line_of_sight(inflated_grid, in_x_m[i], in_y_m[i], in_x_m[j], in_y_m[j])) {
                --j;
            }
        }
        keep[nk++] = j;
        i = j;
    }

    static float kx[config::tuning::max_path_points];
    static float ky[config::tuning::max_path_points];
    for (uint16_t k = 0u; k < nk; ++k) {
        kx[k] = in_x_m[keep[k]];
        ky[k] = in_y_m[keep[k]];
    }
    if (pivots != nullptr && pivots->obstacles != nullptr) {
        clear_pivots(inflated_grid, *pivots, kx, ky, nk);
    }

    float total = 0.0f;
    for (uint16_t k = 1u; k < nk; ++k) {
        total += std::hypot(kx[k] - kx[k - 1u], ky[k] - ky[k - 1u]);
    }
    float step = (step_m > 1e-3f) ? step_m : 0.025f;
    // Points: one per step plus one per kept point (each segment ends on its corner).
    const float room = static_cast<float>(max_out) - static_cast<float>(nk);
    if (room > 0.0f && total / step > room) {
        step = total / room;
    }

    uint16_t out = 0u;
    out_x_m[out] = kx[0];
    out_y_m[out] = ky[0];
    ++out;
    for (uint16_t k = 1u; k < nk && out < max_out; ++k) {
        const float x0 = kx[k - 1u];
        const float y0 = ky[k - 1u];
        const float x1 = kx[k];
        const float y1 = ky[k];
        const int parts = static_cast<int>(std::ceil(std::hypot(x1 - x0, y1 - y0) / (step * 1.0001f)));
        for (int p = 1; p <= parts && out < max_out; ++p) {
            const float f = static_cast<float>(p) / static_cast<float>(parts);
            out_x_m[out] = x0 + f * (x1 - x0);
            out_y_m[out] = y0 + f * (y1 - y0);
            ++out;
        }
    }
    return out;
}

uint16_t first_blocked_point(const core::map_snapshot& inflated_grid,
                             const float* x_m,
                             const float* y_m,
                             uint16_t n,
                             uint16_t from) {
    if (x_m == nullptr || y_m == nullptr) {
        return n;
    }
    for (uint16_t k = from; k < n; ++k) {
        const uint16_t a = (k > 0u) ? static_cast<uint16_t>(k - 1u) : 0u;
        if (!line_of_sight(inflated_grid, x_m[a], y_m[a], x_m[k], y_m[k])) {
            return k;
        }
    }
    return n;
}

bool escape_start(const core::map_snapshot& inflated_grid,
                  float x_m,
                  float y_m,
                  float max_m,
                  float& out_x_m,
                  float& out_y_m) {
    int c0 = 0;
    int r0 = 0;
    if (!world_to_grid(inflated_grid, x_m, y_m, c0, r0)) {
        return false;
    }
    if (!is_blocked(inflated_grid, c0, r0)) {
        out_x_m = x_m;
        out_y_m = y_m;
        return true;
    }
    const int reach = static_cast<int>(std::ceil(max_m / inflated_grid.cell_size_m));
    float best = max_m;
    bool found = false;
    for (int r = r0 - reach; r <= r0 + reach; ++r) {
        for (int c = c0 - reach; c <= c0 + reach; ++c) {
            if (c < 0 || r < 0 || c >= static_cast<int>(inflated_grid.cols) || r >= static_cast<int>(inflated_grid.rows) ||
                is_blocked(inflated_grid, c, r)) {
                continue;
            }
            float cx = 0.0f;
            float cy = 0.0f;
            grid_to_world(inflated_grid, c, r, cx, cy);
            const float d = std::hypot(cx - x_m, cy - y_m);
            if (d <= best) {
                best = d;
                out_x_m = cx;
                out_y_m = cy;
                found = true;
            }
        }
    }
    return found;
}

void plan_gap_fallback(const core::pose& robot_pose,
                       const core::obstacle_summary& lidar_obs,
                       const core::sonar_sample sonars[5],
                       float goal_x_m,
                       float goal_y_m,
                       float lookahead_m,
                       float& out_target_x_m,
                       float& out_target_y_m) {
    const float step_dist = (lookahead_m > 0.05f) ? lookahead_m : 0.15f;
    const float dx_goal = goal_x_m - robot_pose.x_m;
    const float dy_goal = goal_y_m - robot_pose.y_m;
    const float desired_world_yaw = (std::fabs(dx_goal) > 1e-5f || std::fabs(dy_goal) > 1e-5f)
                                        ? std::atan2(dy_goal, dx_goal)
                                        : robot_pose.angle_rad;
    const float desired_rel_yaw = core::wrap_angle_rad(desired_world_yaw - robot_pose.angle_rad);

    // No front echo means nothing within sonar range, not an obstacle at that range: let the LiDAR decide.
    float front_clear = config::tuning::lidar_max_range_m;
    if (sonars != nullptr && sonars[0].status == core::sample_status::ok &&
        !sonars[0].no_echo && !sonars[0].stuck && std::isfinite(sonars[0].range_m)) {
        front_clear = sonars[0].range_m;
    }

    float best_rel_yaw = desired_rel_yaw;
    float best_score = -1e9f;

    const float sector_step = core::k_two_pi / 8.0f;
    for (size_t s = 0u; s < 8u; ++s) {
        const float sec_rel = core::wrap_angle_rad(static_cast<float>(s) * sector_step);
        float clearance = config::tuning::lidar_max_range_m;
        if (lidar_obs.status == core::sample_status::ok && lidar_obs.sector_valid[s]) {
            clearance = lidar_obs.sector_min_range_m[s];
        }
        if (s == 0u && front_clear < clearance) {
            clearance = front_clear;
        }

        const float angle_err = std::fabs(core::wrap_angle_rad(sec_rel - desired_rel_yaw));
        const float clamped_clear = core::clamp_float(clearance, 0.0f, 1.5f);
        const float score = (clamped_clear * 1.2f) - (angle_err * 0.6f);
        if (score > best_score) {
            best_score = score;
            best_rel_yaw = sec_rel;
        }
    }

    const float chosen_world_yaw = core::wrap_angle_rad(robot_pose.angle_rad + best_rel_yaw);
    out_target_x_m = robot_pose.x_m + step_dist * std::cos(chosen_world_yaw);
    out_target_y_m = robot_pose.y_m + step_dist * std::sin(chosen_world_yaw);
}

}  // namespace perabot::planning
