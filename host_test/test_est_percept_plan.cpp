#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "astar.h"
#include "deskew.h"
#include "occupancy.h"
#include "pose_estimator.h"
#include "pose_history.h"
#include "scan_assembler.h"
#include "units.h"

namespace {

perabot::core::wheel_sample make_wheels(uint64_t t_us,
                                        uint32_t seq,
                                        int32_t l_cnt,
                                        int32_t r_cnt,
                                        float l_mps,
                                        float r_mps) {
    perabot::core::wheel_sample w{};
    w.timestamp_us = t_us;
    w.seq = seq;
    w.status = perabot::core::sample_status::ok;
    w.left_count = l_cnt;
    w.right_count = r_cnt;
    w.left_speed_mps = l_mps;
    w.right_speed_mps = r_mps;
    return w;
}

perabot::core::imu_sample make_imu(uint64_t t_us, uint32_t seq, float yaw_rad) {
    perabot::core::imu_sample s{};
    s.timestamp_us = t_us;
    s.seq = seq;
    s.status = perabot::core::sample_status::ok;
    s.frame_index = static_cast<uint8_t>(seq & 0xFFu);
    s.yaw_rad = yaw_rad;
    s.pitch_rad = 0.0f;
    s.roll_rad = 0.0f;
    s.accel_x = 0.0f;
    s.accel_y = 0.0f;
    s.accel_z = 9.81f;
    return s;
}

void populate_sector_with_cube(perabot::core::lidar_sector& sec,
                               uint64_t t0_us,
                               uint64_t t1_us,
                               float robot_x,
                               float robot_y,
                               float robot_yaw,
                               float cube_x,
                               float cube_y) {
    sec.start_time_us = t0_us;
    sec.end_time_us = t1_us;
    sec.rpm = 300.0f;
    sec.packet_count = 0;

    uint16_t idx = 0u;
    const float half = 0.05f;
    for (int s = 0; s < 4; ++s) {
        for (int k = -2; k <= 2; ++k) {
            if (idx >= perabot::config::tuning::max_sector_points) {
                break;
            }
            const float u = static_cast<float>(k) * 0.02f;
            float wx = cube_x;
            float wy = cube_y;
            if (s == 0) {
                wx = cube_x - half;
                wy = cube_y + u;
            } else if (s == 1) {
                wx = cube_x + half;
                wy = cube_y + u;
            } else if (s == 2) {
                wx = cube_x + u;
                wy = cube_y - half;
            } else {
                wx = cube_x + u;
                wy = cube_y + half;
            }

            const float dx_w = wx - robot_x;
            const float dy_w = wy - robot_y;
            const float cos_y = std::cos(robot_yaw);
            const float sin_y = std::sin(robot_yaw);
            const float xr = dx_w * cos_y + dy_w * sin_y - 0.010f;
            const float yr = -dx_w * sin_y + dy_w * cos_y;
            const float rng = std::sqrt(xr * xr + yr * yr);
            const float ang = perabot::core::wrap_angle_rad(std::atan2(yr, xr));

            sec.range_m[idx] = rng;
            sec.angle_rad[idx] = ang;
            sec.flags[idx] = 0x00u;
            ++idx;
        }
    }
    sec.point_count = idx;
}

}  // namespace

int main() {
    using perabot::core::k_half_pi;
    using perabot::core::lidar_sector;
    using perabot::core::map_snapshot;
    using perabot::core::obstacle_summary;
    using perabot::core::pose;
    using perabot::core::sonar_sample;
    using perabot::estimation::pose_estimator;
    using perabot::estimation::pose_history;
    using perabot::perception::assembled_point;
    using perabot::perception::build_obstacle_summary;
    using perabot::perception::deskew;
    using perabot::perception::deskewed_point;
    using perabot::perception::inflate_occupancy;
    using perabot::perception::init_occupancy;
    using perabot::perception::scan_assembler;
    using perabot::perception::update_occupancy_from_lidar;
    using perabot::perception::update_occupancy_from_sonar;
    using perabot::planning::astar_result;
    using perabot::planning::plan_astar_bounded;
    using perabot::planning::plan_gap_fallback;

    pose init_pose{};
    init_pose.timestamp_us = 0;
    init_pose.seq = 0;
    init_pose.x_m = 0.61f;
    init_pose.y_m = 0.20f;
    init_pose.angle_rad = k_half_pi;  // Facing +y along the 2.44 m length
    init_pose.quality = 1.0f;

    pose_estimator est;
    est.init(init_pose, 0.122f, 0.0f, 0.0f);

    pose_history hist;
    hist.push(init_pose);

    pose cur_pose = init_pose;
    for (uint32_t step_idx = 1; step_idx <= 500; ++step_idx) {
        const uint64_t t_us = static_cast<uint64_t>(step_idx) * 5000ULL;
        const int32_t cnt = static_cast<int32_t>(step_idx) * 2;
        cur_pose = est.step(0.005f, make_wheels(t_us, step_idx, cnt, cnt, 0.20f, 0.20f),
                            make_imu(t_us, step_idx, k_half_pi), nullptr, t_us);
        hist.push(cur_pose);
    }

    assert(std::fabs(cur_pose.y_m - 0.70f) < 1e-2f);
    assert(hist.size() == pose_history::k_capacity);

    lidar_sector sec{};
    populate_sector_with_cube(sec, 2450000ULL, 2500000ULL,
                              cur_pose.x_m, cur_pose.y_m, cur_pose.angle_rad,
                              0.45f, 1.10f);

    scan_assembler asm_mod;
    asm_mod.set_lidar_extrinsics(0.010f, 0.0f, 0.0f, 1.0f);
    assembled_point rob_pts[perabot::config::tuning::max_sector_points]{};
    const size_t n_rob = asm_mod.assemble_sector(sec, hist, rob_pts, sec.point_count);
    assert(n_rob > 0u);

    deskew dk;
    dk.set_lidar_extrinsics(0.010f, 0.0f, 0.0f, 1.0f);
    deskewed_point world_pts[perabot::config::tuning::max_sector_points]{};
    const size_t n_world = dk.deskew_sector_to_trial_frame(sec, hist, world_pts, sec.point_count);
    assert(n_world == n_rob);

    float wx[perabot::config::tuning::max_sector_points]{};
    float wy[perabot::config::tuning::max_sector_points]{};
    bool wvalid[perabot::config::tuning::max_sector_points]{};
    for (size_t i = 0; i < sec.point_count; ++i) {
        wx[i] = world_pts[i].x_world_m;
        wy[i] = world_pts[i].y_world_m;
        wvalid[i] = world_pts[i].valid;
    }

    map_snapshot raw_map{};
    init_occupancy(raw_map, 0.0f, 0.0f, 0.025f, 49u, 98u);
    update_occupancy_from_lidar(raw_map, wx, wy, wvalid, sec.point_count,
                                cur_pose.x_m, cur_pose.y_m, 0.010f, 0.0f, cur_pose.angle_rad);

    sonar_sample sonars[5]{};
    for (int i = 0; i < 5; ++i) {
        sonars[i].sensor_id = static_cast<uint8_t>(i);
        sonars[i].status = perabot::core::sample_status::no_echo;
        sonars[i].no_echo = true;
    }
    update_occupancy_from_sonar(raw_map, sonars[0], cur_pose);

    map_snapshot inflated{};
    inflate_occupancy(raw_map, inflated, 0.09f);

    const obstacle_summary obs = build_obstacle_summary(&sec, sonars, 2500000ULL, 1u);
    float fb_x = 0.0f;
    float fb_y = 0.0f;
    plan_gap_fallback(cur_pose, obs, sonars, 0.61f, 1.60f, 0.15f, fb_x, fb_y);
    assert(std::isfinite(fb_x) && std::isfinite(fb_y));

    const astar_result plan = plan_astar_bounded(inflated, cur_pose.x_m, cur_pose.y_m,
                                                 0.61f, 1.60f, 20000u);
    assert(plan.found);
    assert(plan.path_len >= 2u);

    for (uint16_t i = 0; i < plan.path_len; ++i) {
        const float dx = plan.path_x[i] - 0.45f;
        const float dy = plan.path_y[i] - 1.10f;
        assert(std::sqrt(dx * dx + dy * dy) > 0.08f);
    }

    std::printf("test_est_percept_plan passed (waypoints=%u, fallback=(%.3f,%.3f))\n",
                static_cast<unsigned>(plan.path_len), fb_x, fb_y);
    return 0;
}
