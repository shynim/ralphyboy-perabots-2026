#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "pose_history.h"
#include "scan_assembler.h"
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
    using perabot::core::lidar_sector;
    using perabot::estimation::pose_history;
    using perabot::perception::assembled_point;
    using perabot::perception::scan_assembler;

    pose_history hist;
    hist.push(make_pose(100000ULL, 1, 0.10f, 0.20f, 0.0f));
    hist.push(make_pose(150000ULL, 2, 0.20f, 0.20f, 0.0f));

    lidar_sector sec{};
    sec.start_time_us = 100000ULL;
    sec.end_time_us = 150000ULL;
    sec.rpm = 300.0f;
    sec.point_count = 3;
    sec.packet_count = 1;
    sec.packet_time_us[0] = 100000ULL;

    // Point 0: straight ahead at 1.00 m -> robot x = 0.01 + 1.00 = 1.01 m, y = 0.0 m
    sec.range_m[0] = 1.00f;
    sec.angle_rad[0] = 0.0f;
    sec.flags[0] = 0x01u;

    // Point 1: left (+90 deg) at 0.50 m -> robot x = 0.01 m, y = 0.50 m
    sec.range_m[1] = 0.50f;
    sec.angle_rad[1] = k_half_pi;
    sec.flags[1] = 0x01u;

    // Point 2: inside <0.15 m blind zone -> invalid
    sec.range_m[2] = 0.10f;
    sec.angle_rad[2] = 0.0f;
    sec.flags[2] = 0x01u;

    scan_assembler asm_mod;
    asm_mod.set_lidar_extrinsics(0.010f, 0.0f, 0.0f, 1.0f);

    assembled_point pts[3]{};
    const size_t valid_cnt = asm_mod.assemble_sector(sec, hist, pts, 3);
    assert(valid_cnt == 2);
    assert(pts[0].valid);
    assert(approx_eq(pts[0].x_robot_m, 1.01f));
    assert(approx_eq(pts[0].y_robot_m, 0.0f));

    assert(pts[1].valid);
    assert(approx_eq(pts[1].x_robot_m, 0.01f));
    assert(approx_eq(pts[1].y_robot_m, 0.50f));

    assert(!pts[2].valid);

    std::printf("test_scan_assembler passed\n");
    return 0;
}
