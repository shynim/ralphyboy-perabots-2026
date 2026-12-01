#pragma once

#include <cstddef>
#include <cstdint>

#include "pose_history.h"
#include "tuning.h"
#include "types.h"

namespace perabot::perception {

struct assembled_point {
    uint64_t timestamp_us;
    float x_robot_m;
    float y_robot_m;
    float range_m;
    float bearing_rad;
    uint8_t flags;
    bool valid;
};

class scan_assembler {
public:
    static constexpr size_t k_max_points = config::tuning::max_sector_points;
    static constexpr float k_min_valid_range_m = 0.15f;
    static constexpr float k_max_valid_range_m = 6.00f;

    scan_assembler() noexcept = default;

    void set_lidar_extrinsics(float lidar_x_m,
                              float lidar_y_m,
                              float lidar_yaw_offset_rad,
                              float lidar_dir_sign) noexcept;

    size_t assemble_sector(const core::lidar_sector& sector,
                           const estimation::pose_history& history,
                           assembled_point* out_points,
                           size_t max_out) const noexcept;

    void assemble_sector(const core::lidar_sector& sector,
                         const estimation::pose_history& history,
                         float lidar_x_m,
                         float lidar_y_m,
                         float lidar_yaw_offset_rad,
                         float lidar_dir_sign,
                         float* out_x_robot,
                         float* out_y_robot,
                         bool* out_valid,
                         size_t max_pts) const noexcept;

private:
    float lidar_x_m_{0.010f};
    float lidar_y_m_{0.0f};
    float lidar_yaw_offset_rad_{0.0f};
    float lidar_dir_sign_{1.0f};
};

}  // namespace perabot::perception
