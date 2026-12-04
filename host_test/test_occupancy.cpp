#include <cassert>
#include <cstdint>
#include <iostream>

#include "occupancy.h"
#include "tuning.h"
#include "types.h"

int main() {
    using namespace perabot::core;
    using namespace perabot::perception;
    using namespace perabot::config::tuning;

    map_snapshot raw_map{};
    init_occupancy(raw_map, 0.0f, 0.0f, 0.025f, 49u, 98u);
    assert(raw_map.cols == 49u);
    assert(raw_map.rows == 98u);
    assert(raw_map.grid[0] == static_cast<uint8_t>(cell_state::cell_occupied));
    assert(raw_map.grid[10 * 49 + 10] == static_cast<uint8_t>(cell_state::cell_unknown));

    // Valid LiDAR hit at (0.60, 0.80) from robot at (0.60, 0.20), yaw = 0
    const float pts_x[2] = {0.60f, 0.62f};
    const float pts_y[2] = {0.80f, 0.22f}; // second point is ~0.028 m away (< 0.15 m blind zone)
    const bool valid[2] = {true, true};
    update_occupancy_from_lidar(raw_map, pts_x, pts_y, valid, 2u, 0.60f, 0.20f, 0.010f, 0.0f, 0.0f);

    const int hit_c = static_cast<int>(0.60f / 0.025f);
    const int hit_r = static_cast<int>(0.80f / 0.025f);
    assert(raw_map.grid[static_cast<size_t>(hit_r) * 49u + static_cast<size_t>(hit_c)] ==
           static_cast<uint8_t>(cell_state::cell_occupied));

    // Inflate obstacles by 0.090 m
    map_snapshot inflated{};
    inflate_occupancy(raw_map, inflated, 0.090f);
    assert(inflated.grid[static_cast<size_t>(hit_r + 2) * 49u + static_cast<size_t>(hit_c)] ==
           static_cast<uint8_t>(cell_state::cell_occupied));

    // Obstacle summary with front sonar at 0.25 m (inside the 0.30 m sonar range)
    sonar_sample sonars[5]{};
    sonars[0].timestamp_us = 1000ull;
    sonars[0].seq = 1u;
    sonars[0].status = sample_status::ok;
    sonars[0].sensor_id = 0u;
    sonars[0].range_m = 0.25f;

    lidar_sector sec{};
    sec.point_count = 0u;
    const obstacle_summary sum = build_obstacle_summary(&sec, sonars, 1000ull, 1u);
    assert(sum.sector_valid[0]);
    assert(sum.min_front_range_m > 0.24f && sum.min_front_range_m < 0.26f);

    std::cout << "occupancy PC test PASSED\n";
    return 0;
}