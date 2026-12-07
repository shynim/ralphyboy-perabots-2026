#pragma once

#include <cstddef>
#include <cstdint>

#include "occupancy.h"
#include "tuning.h"
#include "types.h"

namespace perabot::perception {

// Evidence occupancy grid (step 6a). Each cell keeps a small evidence count instead of a sticky state:
//   a LiDAR return in the cell adds hit, a ray passing through removes miss (not within ray_keep_m of its
//   own return, so rays grazing a cube edge do not eat it). Occupied at >= occupied; free once seen with <= 0;
//   in between (or never seen) unknown. A real cube, hit every turn, stays solid; a one-off false return
//   (reflection, a pose glitch) never reaches the threshold or fades. Border cells can be fixed walls.
// snapshot() writes the plain cell_state codes, so inflate_occupancy and A* read it unchanged.
struct occupancy_params {
    int16_t hit = config::tuning::map_hit_evidence;
    int16_t miss = config::tuning::map_miss_evidence;
    int16_t occupied = config::tuning::map_occupied_evidence;
    int16_t max_evidence = config::tuning::map_evidence_max;
    int16_t min_evidence = config::tuning::map_evidence_min;
    float max_range_m = config::tuning::map_max_range_m;  // returns further away only clear, up to this
    float ray_keep_m = config::tuning::map_ray_keep_m;    // a ray does not clear cells this close to its return
    bool latch_occupied = config::tuning::map_latch_occupied;  // occupied cells are never cleared (static obstacles)
};

class occupancy_grid {
public:
    occupancy_grid() noexcept = default;

    // False if the size does not fit tuning::max_grid_cells. border_walls: outer ring fixed occupied.
    bool init(float origin_x_m, float origin_y_m, float cell_m, uint8_t cols, uint8_t rows,
              bool border_walls) noexcept;
    void set_params(const occupancy_params& p) noexcept { p_ = p; }
    const occupancy_params& params() const noexcept { return p_; }

    // One LiDAR beam in the map frame: sensor at (sx, sy), return at (px, py).
    void add_ray(float sx_m, float sy_m, float px_m, float py_m) noexcept;
    // An ultrasonic echo at (x, y): evidence only (a cone cannot clear cells), weight instead of hit. The cell is not
    // marked as seen by the LiDAR; `near`: a confirmed echo at close range, accurate enough to count like a LiDAR
    // return (mark_unconfirmed snapshots show far-only sonar cells as cell_unconfirmed, near ones as cell_occupied,
    // so cube completion can use them).
    void add_point_hit(float x_m, float y_m, int16_t weight, bool near = false) noexcept;
    // Sonar growth (sonar_grow): evidence for a cell next to a sensed obstacle. Marked grown, not sensed: a grown
    // cell never anchors further growth.
    void add_grow_hit(float x_m, float y_m, int16_t weight) noexcept;
    // Occupied and found by a sensor directly (a LiDAR return or a placed sonar point), not a fixed wall: an anchor.
    bool sensed(int col, int row) const noexcept;
    // 1 where an occupied cell exists only because the sonars grew it (record 47 layer 3), else 0. cols x rows.
    void grown_cells(uint8_t* out) const noexcept;
    // Make a border cell an ordinary cell again (Trial 1: the door in the right wall).
    void clear_fixed(int col, int row) noexcept;

    cell_state state(int col, int row) const noexcept;
    int16_t evidence(int col, int row) const noexcept;
    // A fixed border cell (Trial 1: the field's walls); outside the map counts as fixed.
    bool fixed(int col, int row) const noexcept;
    bool world_to_cell(float x_m, float y_m, int& col, int& row) const noexcept;
    // seq counts snapshots. mark_unconfirmed: occupied cells the LiDAR never hit are written as cell_unconfirmed.
    void snapshot(core::map_snapshot& out, uint64_t now_us, bool mark_unconfirmed = false) noexcept;
    // Which sensor found each occupied cell (not the fixed walls): 0 none, 1 LiDAR, 2 sonar, 3 both. cols x rows.
    void source_cells(uint8_t* out) const noexcept;

    uint8_t cols() const noexcept { return cols_; }
    uint8_t rows() const noexcept { return rows_; }
    float cell_m() const noexcept { return cell_m_; }
    float origin_x_m() const noexcept { return origin_x_m_; }
    float origin_y_m() const noexcept { return origin_y_m_; }
    uint32_t rays() const noexcept { return rays_; }

private:
    static constexpr uint8_t k_seen = 0x01u;
    static constexpr uint8_t k_fixed = 0x02u;
    static constexpr uint8_t k_lidar = 0x04u;  // a LiDAR return landed here
    static constexpr uint8_t k_sonar = 0x08u;  // an ultrasonic echo was put here
    static constexpr uint8_t k_sonar_near = 0x10u;  // ... a close, confirmed one (counts like the LiDAR)
    static constexpr uint8_t k_grown = 0x20u;       // sonar growth of a sensed obstacle

    size_t index(int col, int row) const noexcept {
        return static_cast<size_t>(row) * cols_ + static_cast<size_t>(col);
    }

    occupancy_params p_{};
    int8_t ev_[config::tuning::max_grid_cells]{};
    uint8_t bits_[config::tuning::max_grid_cells]{};
    float origin_x_m_{0.0f};
    float origin_y_m_{0.0f};
    float cell_m_{0.025f};
    uint8_t cols_{0u};
    uint8_t rows_{0u};
    uint32_t rays_{0u};
    uint32_t snapshot_seq_{0u};
};

}  // namespace perabot::perception
