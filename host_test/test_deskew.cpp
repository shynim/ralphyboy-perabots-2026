#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "deskew.h"
#include "pose_history.h"
#include "units.h"

namespace {

bool approx_eq(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) <= eps;
}

perabot::core::pose make_pose(uint64_t t_us, uint32_t seq, float x, float y, float yaw) {
    perabot::core::pose p{};
    p.timestamp_us = t_us;
    p.seq = seq;
    p.x_m = x;
    p.y_m = y;
    p.angle_rad = yaw;
    p.speed_mps = 0.2f;
    p.turn_rate_radps = 0.0f;
    p.quality = 1.0f;
    return p;
}

}  // namespace

int main() {
    using perabot::core::k_half_pi;
    using perabot::core::k_pi;
    using perabot::core::lidar_sector;
    using perabot::estimation::pose_history;
    using perabot::perception::deskew;
    using perabot::perception::deskewed_point;

    pose_history hist;
    hist.push(make_pose(100000ULL, 1, 0.20f, 0.10f, 0.0f));
    hist.push(make_pose(120000ULL, 2, 0.40f, 0.10f, k_half_pi));

    lidar_sector sec{};
    sec.start_time_us = 100000ULL;
    sec.end_time_us = 120000ULL;
    sec.rpm = 300.0f;
    sec.point_count = 4;
    sec.packet_count = 0;

    // Point 0 at t = 100,000 us (yaw = 0): range 1.00 m -> x_robot = 1.01 -> world (1.21, 0.10)
    sec.range_m[0] = 1.00f;
    sec.angle_rad[0] = 0.0f;
    sec.flags[0] = 0x01u;

    // Point 1 at t = 106,666 us (alpha = 1/3 -> yaw = pi/6, x = 0.26667, y = 0.10)
    sec.range_m[1] = 0.50f;
    sec.angle_rad[1] = 0.0f;
    sec.flags[1] = 0x01u;

    // Point 2 at t = 113,333 us (alpha = 2/3 -> yaw = pi/3, x = 0.33333, y = 0.10)
    sec.range_m[2] = 0.50f;
    sec.angle_rad[2] = 0.0f;
    sec.flags[2] = 0x01u;

    // Point 3: invalid flag -> invalid
    sec.range_m[3] = 0.80f;
    sec.angle_rad[3] = 0.0f;
    sec.flags[3] = 0x00u;  // invalid (lidar_driver: bit 0x01 = valid)

    deskew dk;
    dk.set_lidar_extrinsics(0.010f, 0.0f, 0.0f, 1.0f);

    deskewed_point pts[4]{};
    const size_t valid_cnt = dk.deskew_sector_to_trial_frame(sec, hist, pts, 4);
    assert(valid_cnt == 3);

    assert(pts[0].valid);
    assert(approx_eq(pts[0].x_world_m, 1.21f));
    assert(approx_eq(pts[0].y_world_m, 0.10f));

    const float yaw1 = k_pi / 6.0f;
    const float x1_exp = (0.20f + (0.40f - 0.20f) / 3.0f) + 0.51f * std::cos(yaw1);
    const float y1_exp = 0.10f + 0.51f * std::sin(yaw1);
    assert(pts[1].valid);
    assert(approx_eq(pts[1].x_world_m, x1_exp));
    assert(approx_eq(pts[1].y_world_m, y1_exp));

    const float yaw2 = (2.0f * k_pi) / 6.0f;
    const float x2_exp = (0.20f + (2.0f * (0.40f - 0.20f)) / 3.0f) + 0.51f * std::cos(yaw2);
    const float y2_exp = 0.10f + 0.51f * std::sin(yaw2);
    assert(pts[2].valid);
    assert(approx_eq(pts[2].x_world_m, x2_exp));
    assert(approx_eq(pts[2].y_world_m, y2_exp));

    assert(!pts[3].valid);

    std::printf("test_deskew passed\n");
    return 0;
}
