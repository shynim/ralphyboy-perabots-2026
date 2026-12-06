#include "occupancy.h"

#include <cmath>
#include <cstring>

#include "units.h"

namespace perabot::perception {

namespace {

inline size_t cell_index(const core::map_snapshot& map, int col, int row) {
    return static_cast<size_t>(row) * static_cast<size_t>(map.cols) + static_cast<size_t>(col);
}

inline bool world_to_cell(const core::map_snapshot& map, float x_m, float y_m, int& out_col, int& out_row) {
    if (map.cell_size_m <= 0.0f || map.cols == 0u || map.rows == 0u) {
        return false;
    }
    const float fx = (x_m - map.origin_x_m) / map.cell_size_m;
    const float fy = (y_m - map.origin_y_m) / map.cell_size_m;
    if (fx < 0.0f || fy < 0.0f) {
        return false;
    }
    const int c = static_cast<int>(std::floor(fx));
    const int r = static_cast<int>(std::floor(fy));
    if (c < 0 || r < 0 || c >= static_cast<int>(map.cols) || r >= static_cast<int>(map.rows)) {
        return false;
    }
    out_col = c;
    out_row = r;
    return true;
}

inline void mark_ray_free(core::map_snapshot& map, int c0, int r0, int c1, int r1) {
    int dc = std::abs(c1 - c0);
    int dr = std::abs(r1 - r0);
    int sc = (c0 < c1) ? 1 : -1;
    int sr = (r0 < r1) ? 1 : -1;
    int err = dc - dr;

    int c = c0;
    int r = r0;
    while (c != c1 || r != r1) {
        if (c >= 0 && r >= 0 && c < static_cast<int>(map.cols) && r < static_cast<int>(map.rows)) {
            const size_t idx = cell_index(map, c, r);
            if (map.grid[idx] != static_cast<uint8_t>(cell_state::cell_occupied)) {
                map.grid[idx] = static_cast<uint8_t>(cell_state::cell_free);
            }
        }
        const int e2 = 2 * err;
        if (e2 > -dr) {
            err -= dr;
            c += sc;
        }
        if (e2 < dc) {
            err += dc;
            r += sr;
        }
    }
}

inline size_t angle_to_sector_8(float angle_rad) {
    const double step = static_cast<double>(core::k_two_pi) / 8.0;
    const double two_pi = static_cast<double>(core::k_two_pi);
    double shifted = static_cast<double>(core::wrap_angle_rad(angle_rad)) + (step * 0.5);
    while (shifted < 0.0) {
        shifted += two_pi;
    }
    while (shifted >= two_pi) {
        shifted -= two_pi;
    }
    const size_t idx = static_cast<size_t>(shifted / step);
    return (idx >= 8u) ? 7u : idx;
}

}  // namespace

void init_occupancy(core::map_snapshot& map,
                    float origin_x_m,
                    float origin_y_m,
                    float cell_size_m,
                    uint8_t cols,
                    uint8_t rows) {
    std::memset(&map, 0, sizeof(map));
    if (cell_size_m <= 0.0f || cols == 0u || rows == 0u) {
        return;
    }
    const size_t total = static_cast<size_t>(cols) * static_cast<size_t>(rows);
    if (total > config::tuning::max_grid_cells) {
        return;
    }

    map.cols = cols;
    map.rows = rows;
    map.cell_size_m = cell_size_m;
    map.origin_x_m = origin_x_m;
    map.origin_y_m = origin_y_m;

    std::memset(map.grid, static_cast<int>(cell_state::cell_unknown), total);

    for (uint8_t c = 0u; c < cols; ++c) {
        map.grid[cell_index(map, static_cast<int>(c), 0)] = static_cast<uint8_t>(cell_state::cell_occupied);
        map.grid[cell_index(map, static_cast<int>(c), static_cast<int>(rows - 1u))] =
            static_cast<uint8_t>(cell_state::cell_occupied);
    }
    for (uint8_t r = 0u; r < rows; ++r) {
        map.grid[cell_index(map, 0, static_cast<int>(r))] = static_cast<uint8_t>(cell_state::cell_occupied);
        map.grid[cell_index(map, static_cast<int>(cols - 1u), static_cast<int>(r))] =
            static_cast<uint8_t>(cell_state::cell_occupied);
    }
}

void update_occupancy_from_lidar(core::map_snapshot& map,
                                 const float* pts_x_m,
                                 const float* pts_y_m,
                                 const bool* valid,
                                 size_t count,
                                 float robot_x_m,
                                 float robot_y_m,
                                 float lidar_x_m,
                                 float lidar_y_m,
                                 float robot_yaw_rad) {
    if (pts_x_m == nullptr || pts_y_m == nullptr || map.cell_size_m <= 0.0f) {
        return;
    }

    const float cos_y = std::cos(robot_yaw_rad);
    const float sin_y = std::sin(robot_yaw_rad);
    const float sx = robot_x_m + lidar_x_m * cos_y - lidar_y_m * sin_y;
    const float sy = robot_y_m + lidar_x_m * sin_y + lidar_y_m * cos_y;

    int start_c = 0;
    int start_r = 0;
    const bool has_start = world_to_cell(map, sx, sy, start_c, start_r);

    for (size_t i = 0u; i < count; ++i) {
        if (valid != nullptr && !valid[i]) {
            continue;
        }
        const float px = pts_x_m[i];
        const float py = pts_y_m[i];
        if (!std::isfinite(px) || !std::isfinite(py)) {
            continue;
        }

        const float dx = px - sx;
        const float dy = py - sy;
        const float dist = std::sqrt(dx * dx + dy * dy);
        if (dist < config::tuning::lidar_min_range_m || dist > config::tuning::lidar_max_range_m) {
            continue;
        }

        int hit_c = 0;
        int hit_r = 0;
        if (!world_to_cell(map, px, py, hit_c, hit_r)) {
            continue;
        }

        if (has_start) {
            mark_ray_free(map, start_c, start_r, hit_c, hit_r);
        }
        map.grid[cell_index(map, hit_c, hit_r)] = static_cast<uint8_t>(cell_state::cell_occupied);
    }
}

void update_occupancy_from_sonar(core::map_snapshot& map,
                                 const core::sonar_sample& sonar,
                                 const core::pose& robot_pose) {
    if (sonar.status != core::sample_status::ok || sonar.no_echo || sonar.stuck) {
        return;
    }
    if (sonar.sensor_id >= config::geometry::sonar_count || map.cell_size_m <= 0.0f) {
        return;
    }
    if (sonar.range_m < config::tuning::sonar_min_range_m || sonar.range_m > config::tuning::sonar_max_range_m) {
        return;
    }

    const config::geometry::sensor_pose_2d& sp = config::geometry::sonar_poses[sonar.sensor_id];
    const float cos_r = std::cos(robot_pose.angle_rad);
    const float sin_r = std::sin(robot_pose.angle_rad);

    const float sensor_wx = robot_pose.x_m + sp.x_m * cos_r - sp.y_m * sin_r;
    const float sensor_wy = robot_pose.y_m + sp.x_m * sin_r + sp.y_m * cos_r;
    const float beam_yaw = core::wrap_angle_rad(robot_pose.angle_rad + sp.yaw_rad);

    const float hit_wx = sensor_wx + sonar.range_m * std::cos(beam_yaw);
    const float hit_wy = sensor_wy + sonar.range_m * std::sin(beam_yaw);

    int hit_c = 0;
    int hit_r = 0;
    if (world_to_cell(map, hit_wx, hit_wy, hit_c, hit_r)) {
        map.grid[cell_index(map, hit_c, hit_r)] = static_cast<uint8_t>(cell_state::cell_occupied);
    }
}

void inflate_occupancy(const core::map_snapshot& src,
                       core::map_snapshot& inflated_out,
                       float inflation_radius_m) {
    inflated_out = src;
    if (src.cell_size_m <= 0.0f || src.cols == 0u || src.rows == 0u) {
        return;
    }
    const size_t total = static_cast<size_t>(src.cols) * static_cast<size_t>(src.rows);
    if (total > config::tuning::max_grid_cells) {
        return;
    }

    if (inflation_radius_m <= 0.0f) {
        return;
    }

    const int radius_cells = static_cast<int>(std::ceil(inflation_radius_m / src.cell_size_m));
    const float r2 = inflation_radius_m * inflation_radius_m;

    for (int r = 0; r < static_cast<int>(src.rows); ++r) {
        for (int c = 0; c < static_cast<int>(src.cols); ++c) {
            const uint8_t v = src.grid[cell_index(src, c, r)];
            if (v != static_cast<uint8_t>(cell_state::cell_occupied) &&
                v != static_cast<uint8_t>(cell_state::cell_unconfirmed)) {  // sonar-only cells are obstacles too
                continue;
            }
            const int r_min = (r - radius_cells < 0) ? 0 : (r - radius_cells);
            const int r_max = (r + radius_cells >= static_cast<int>(src.rows))
                                  ? static_cast<int>(src.rows) - 1
                                  : (r + radius_cells);
            const int c_min = (c - radius_cells < 0) ? 0 : (c - radius_cells);
            const int c_max = (c + radius_cells >= static_cast<int>(src.cols))
                                  ? static_cast<int>(src.cols) - 1
                                  : (c + radius_cells);

            for (int nr = r_min; nr <= r_max; ++nr) {
                for (int nc = c_min; nc <= c_max; ++nc) {
                    const float dx = static_cast<float>(nc - c) * src.cell_size_m;
                    const float dy = static_cast<float>(nr - r) * src.cell_size_m;
                    if ((dx * dx + dy * dy) <= r2) {
                        inflated_out.grid[cell_index(inflated_out, nc, nr)] =
                            static_cast<uint8_t>(cell_state::cell_occupied);
                    }
                }
            }
        }
    }
}

core::obstacle_summary build_obstacle_summary(const core::lidar_sector* sector,
                                              const core::sonar_sample sonars[5],
                                              uint64_t now_us,
                                              uint32_t seq) {
    core::obstacle_summary out{};
    out.timestamp_us = now_us;
    out.seq = seq;
    out.status = core::sample_status::ok;
    out.min_front_range_m = config::tuning::lidar_max_range_m;

    for (size_t s = 0u; s < 8u; ++s) {
        out.sector_min_range_m[s] = config::tuning::lidar_max_range_m;
        out.sector_valid[s] = false;
    }

    if (sector != nullptr) {
        const uint16_t n_pts = (sector->point_count > config::tuning::max_sector_points)
                                   ? static_cast<uint16_t>(config::tuning::max_sector_points)
                                   : sector->point_count;
        for (uint16_t i = 0u; i < n_pts; ++i) {
            if (sector->flags[i] == 0u) {
                continue;
            }
            const float r = sector->range_m[i];
            if (!std::isfinite(r) || r < config::tuning::lidar_min_range_m || r > config::tuning::lidar_max_range_m) {
                continue;
            }
            const size_t sec_idx = angle_to_sector_8(sector->angle_rad[i]);
            if (!out.sector_valid[sec_idx] || r < out.sector_min_range_m[sec_idx]) {
                out.sector_min_range_m[sec_idx] = r;
                out.sector_valid[sec_idx] = true;
            }
        }
    }

    if (sonars != nullptr) {
        for (size_t i = 0u; i < config::geometry::sonar_count; ++i) {
            const core::sonar_sample& sm = sonars[i];
            if (sm.status != core::sample_status::ok || sm.no_echo || sm.stuck) {
                continue;
            }
            if (!std::isfinite(sm.range_m) || sm.range_m < config::tuning::sonar_min_range_m ||
                sm.range_m > config::tuning::sonar_max_range_m) {
                continue;
            }
            const size_t sec_idx = angle_to_sector_8(config::geometry::sonar_poses[i].yaw_rad);
            if (!out.sector_valid[sec_idx] || sm.range_m < out.sector_min_range_m[sec_idx]) {
                out.sector_min_range_m[sec_idx] = sm.range_m;
                out.sector_valid[sec_idx] = true;
            }
        }
    }

    if (out.sector_valid[0]) {
        out.min_front_range_m = out.sector_min_range_m[0];
    }

    return out;
}

}  // namespace perabot::perception