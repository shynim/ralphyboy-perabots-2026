#include "occupancy_grid.h"

#include <cmath>
#include <cstring>

namespace perabot::perception {

bool occupancy_grid::init(float origin_x_m, float origin_y_m, float cell_m, uint8_t cols, uint8_t rows,
                          bool border_walls) noexcept {
    cols_ = 0u;
    rows_ = 0u;
    rays_ = 0u;
    if (cell_m <= 0.0f || cols == 0u || rows == 0u ||
        static_cast<size_t>(cols) * rows > config::tuning::max_grid_cells) {
        return false;
    }
    cols_ = cols;
    rows_ = rows;
    cell_m_ = cell_m;
    origin_x_m_ = origin_x_m;
    origin_y_m_ = origin_y_m;
    std::memset(ev_, 0, sizeof(ev_));
    std::memset(bits_, 0, sizeof(bits_));
    if (border_walls) {
        for (int c = 0; c < cols_; ++c) {
            bits_[index(c, 0)] = k_fixed | k_seen;
            bits_[index(c, rows_ - 1)] = k_fixed | k_seen;
        }
        for (int r = 0; r < rows_; ++r) {
            bits_[index(0, r)] = k_fixed | k_seen;
            bits_[index(cols_ - 1, r)] = k_fixed | k_seen;
        }
    }
    return true;
}

void occupancy_grid::clear_fixed(int col, int row) noexcept {
    if (col < 0 || row < 0 || col >= cols_ || row >= rows_) return;
    bits_[index(col, row)] = 0u;
    ev_[index(col, row)] = 0;
}

bool occupancy_grid::world_to_cell(float x_m, float y_m, int& col, int& row) const noexcept {
    if (cols_ == 0u) {
        return false;
    }
    const float fx = (x_m - origin_x_m_) / cell_m_;
    const float fy = (y_m - origin_y_m_) / cell_m_;
    if (!(fx >= 0.0f) || !(fy >= 0.0f) || fx >= static_cast<float>(cols_) || fy >= static_cast<float>(rows_)) {
        return false;  // also rejects NaN
    }
    col = static_cast<int>(fx);
    row = static_cast<int>(fy);
    return true;
}

void occupancy_grid::add_ray(float sx_m, float sy_m, float px_m, float py_m) noexcept {
    if (cols_ == 0u) {
        return;
    }
    float dx = px_m - sx_m;
    float dy = py_m - sy_m;
    const float len = std::sqrt(dx * dx + dy * dy);
    if (!(len > 1e-4f)) {
        return;
    }
    ++rays_;
    // Too far to trust: clear up to max_range, no hit.
    const bool has_hit = (len <= p_.max_range_m);
    float ex = px_m;
    float ey = py_m;
    if (!has_hit) {
        ex = sx_m + dx * (p_.max_range_m / len);
        ey = sy_m + dy * (p_.max_range_m / len);
        dx = ex - sx_m;
        dy = ey - sy_m;
    }

    // Walk the cells the ray crosses (Amanatides-Woo), sensor cell to end cell.
    const float fx = (sx_m - origin_x_m_) / cell_m_;
    const float fy = (sy_m - origin_y_m_) / cell_m_;
    int c = static_cast<int>(std::floor(fx));
    int r = static_cast<int>(std::floor(fy));
    const int c_end = static_cast<int>(std::floor((ex - origin_x_m_) / cell_m_));
    const int r_end = static_cast<int>(std::floor((ey - origin_y_m_) / cell_m_));
    const int step_c = (dx > 0.0f) ? 1 : -1;
    const int step_r = (dy > 0.0f) ? 1 : -1;
    const float t_dx = (std::fabs(dx) > 1e-9f) ? std::fabs(cell_m_ / dx) : 1e30f;
    const float t_dy = (std::fabs(dy) > 1e-9f) ? std::fabs(cell_m_ / dy) : 1e30f;
    float t_mx = (std::fabs(dx) > 1e-9f)
                     ? ((step_c > 0 ? (static_cast<float>(c) + 1.0f - fx) : (fx - static_cast<float>(c))) * t_dx)
                     : 1e30f;
    float t_my = (std::fabs(dy) > 1e-9f)
                     ? ((step_r > 0 ? (static_cast<float>(r) + 1.0f - fy) : (fy - static_cast<float>(r))) * t_dy)
                     : 1e30f;
    const float keep2 = p_.ray_keep_m * p_.ray_keep_m;
    const int max_steps = 2 * (cols_ + rows_);
    for (int i = 0; i < max_steps; ++i) {
        const bool at_end = (c == c_end && r == r_end);
        if (at_end && has_hit) {
            break;  // the return cell itself: hit below
        }
        if (c >= 0 && r >= 0 && c < cols_ && r < rows_) {
            const float cx = origin_x_m_ + (static_cast<float>(c) + 0.5f) * cell_m_;
            const float cy = origin_y_m_ + (static_cast<float>(r) + 0.5f) * cell_m_;
            const float hx = cx - px_m;
            const float hy = cy - py_m;
            const size_t k = index(c, r);
            const bool latched = p_.latch_occupied && ev_[k] >= p_.occupied;
            if ((bits_[k] & k_fixed) == 0u && !latched && (!has_hit || hx * hx + hy * hy > keep2)) {
                const int v = ev_[k] - p_.miss;
                ev_[k] = static_cast<int8_t>((v < p_.min_evidence) ? p_.min_evidence : v);
                bits_[k] |= k_seen;
            }
        }
        if (at_end) {
            break;
        }
        if (t_mx < t_my) {
            if (t_mx > 1.0f) break;
            t_mx += t_dx;
            c += step_c;
        } else {
            if (t_my > 1.0f) break;
            t_my += t_dy;
            r += step_r;
        }
    }
    if (has_hit) {
        int hc = 0;
        int hr = 0;
        if (world_to_cell(px_m, py_m, hc, hr)) {
            const size_t k = index(hc, hr);
            if ((bits_[k] & k_fixed) == 0u) {
                const int v = ev_[k] + p_.hit;
                ev_[k] = static_cast<int8_t>((v > p_.max_evidence) ? p_.max_evidence : v);
                bits_[k] |= k_seen | k_lidar;
            }
        }
    }
}

void occupancy_grid::add_point_hit(float x_m, float y_m, int16_t weight, bool near) noexcept {
    int c = 0;
    int r = 0;
    if (cols_ == 0u || !world_to_cell(x_m, y_m, c, r)) {
        return;
    }
    const size_t k = index(c, r);
    if ((bits_[k] & k_fixed) != 0u) {
        return;
    }
    const int v = ev_[k] + weight;
    ev_[k] = static_cast<int8_t>((v > p_.max_evidence) ? p_.max_evidence : ((v < p_.min_evidence) ? p_.min_evidence : v));
    bits_[k] |= static_cast<uint8_t>(k_seen | k_sonar | (near ? k_sonar_near : 0u));
}

void occupancy_grid::add_grow_hit(float x_m, float y_m, int16_t weight) noexcept {
    int c = 0;
    int r = 0;
    if (cols_ == 0u || !world_to_cell(x_m, y_m, c, r)) {
        return;
    }
    const size_t k = index(c, r);
    if ((bits_[k] & k_fixed) != 0u) {
        return;
    }
    const int v = ev_[k] + weight;
    ev_[k] = static_cast<int8_t>((v > p_.max_evidence) ? p_.max_evidence : ((v < p_.min_evidence) ? p_.min_evidence : v));
    bits_[k] |= static_cast<uint8_t>(k_seen | k_grown);
}

bool occupancy_grid::sensed(int col, int row) const noexcept {
    if (col < 0 || row < 0 || col >= cols_ || row >= rows_) {
        return false;
    }
    const size_t k = index(col, row);
    return (bits_[k] & k_fixed) == 0u && (bits_[k] & (k_lidar | k_sonar)) != 0u && ev_[k] >= p_.occupied;
}

void occupancy_grid::grown_cells(uint8_t* out) const noexcept {
    for (size_t k = 0u; k < static_cast<size_t>(cols_) * rows_; ++k) {
        out[k] = ((bits_[k] & (k_fixed | k_lidar | k_sonar)) == 0u && (bits_[k] & k_grown) != 0u &&
                  ev_[k] >= p_.occupied)
                     ? 1u
                     : 0u;
    }
}

cell_state occupancy_grid::state(int col, int row) const noexcept {
    if (col < 0 || row < 0 || col >= cols_ || row >= rows_) {
        return cell_state::cell_occupied;  // outside the map: treat as a wall
    }
    const size_t k = index(col, row);
    if ((bits_[k] & k_fixed) != 0u || ev_[k] >= p_.occupied) {
        return cell_state::cell_occupied;
    }
    if ((bits_[k] & k_seen) != 0u && ev_[k] <= 0) {
        return cell_state::cell_free;
    }
    return cell_state::cell_unknown;
}

bool occupancy_grid::fixed(int col, int row) const noexcept {
    if (col < 0 || row < 0 || col >= cols_ || row >= rows_) {
        return true;
    }
    return (bits_[index(col, row)] & k_fixed) != 0u;
}

int16_t occupancy_grid::evidence(int col, int row) const noexcept {
    if (col < 0 || row < 0 || col >= cols_ || row >= rows_) {
        return 0;
    }
    return ev_[index(col, row)];
}

void occupancy_grid::snapshot(core::map_snapshot& out, uint64_t now_us, bool mark_unconfirmed) noexcept {
    out.timestamp_us = now_us;
    out.seq = ++snapshot_seq_;
    out.cols = cols_;
    out.rows = rows_;
    out.cell_size_m = cell_m_;
    out.origin_x_m = origin_x_m_;
    out.origin_y_m = origin_y_m_;
    for (int r = 0; r < rows_; ++r) {
        for (int c = 0; c < cols_; ++c) {
            const size_t k = index(c, r);
            cell_state st = state(c, r);
            if (mark_unconfirmed && st == cell_state::cell_occupied &&
                (bits_[k] & (k_fixed | k_lidar | k_sonar_near)) == 0u) {
                st = cell_state::cell_unconfirmed;
            }
            out.grid[k] = static_cast<uint8_t>(st);
        }
    }
}

void occupancy_grid::source_cells(uint8_t* out) const noexcept {
    for (int r = 0; r < rows_; ++r) {
        for (int c = 0; c < cols_; ++c) {
            const size_t k = index(c, r);
            uint8_t v = 0u;
            if ((bits_[k] & k_fixed) == 0u && ev_[k] >= p_.occupied) {
                v = static_cast<uint8_t>(((bits_[k] & k_lidar) != 0u ? 1u : 0u) | ((bits_[k] & k_sonar) != 0u ? 2u : 0u));
            }
            out[k] = v;
        }
    }
}

}  // namespace perabot::perception
