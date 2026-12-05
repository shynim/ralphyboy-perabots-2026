#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "astar.h"
#include "deskew.h"
#include "governor.h"
#include "occupancy.h"
#include "pose_estimator.h"
#include "pose_history.h"
#include "primitives.h"
#include "scan_assembler.h"
#include "units.h"
#include "wheel_pi.h"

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
                               float lidar_x_m,
                               float cube_x,
                               float cube_y) {
    sec.start_time_us = t0_us;
    sec.end_time_us = t1_us;
    sec.rpm = 300.0f;
    sec.packet_count = 0;

    uint16_t idx = 0u;
    const float half = 0.05f;
    for (int s = 0; s < 4; ++s) {
        for (int k = -3; k <= 3; ++k) {
            if (idx >= perabot::config::tuning::max_sector_points) {
                break;
            }
            const float u = static_cast<float>(k) * (0.10f / 6.0f);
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
            const float xr = dx_w * cos_y + dy_w * sin_y - lidar_x_m;
            const float yr = -dx_w * sin_y + dy_w * cos_y;
            const float rng = std::sqrt(xr * xr + yr * yr);
            const float ang = perabot::core::wrap_angle_rad(std::atan2(yr, xr));

            sec.range_m[idx] = rng;
            sec.angle_rad[idx] = ang;
            sec.flags[idx] = 0x01u;
            ++idx;
        }
    }
    sec.point_count = idx;
}

}  // namespace

int main() {
    using perabot::control::governor;
    using perabot::control::governor_state;
    using perabot::control::governor_status;
    using perabot::control::primitive_config;
    using perabot::control::primitive_output;
    using perabot::control::primitive_status;
    using perabot::control::primitives;
    using perabot::control::wheel_pi;
    using perabot::control::wheel_pi_gains;
    using perabot::core::k_half_pi;
    using perabot::core::lidar_sector;
    using perabot::core::map_snapshot;
    using perabot::core::obstacle_summary;
    using perabot::core::pose;
    using perabot::core::sample_status;
    using perabot::core::sonar_sample;
    using perabot::core::wheel_target;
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

    constexpr float k_track_width_m = 0.122f;
    constexpr float k_lidar_x_m = 0.010f;
    constexpr float k_cube_x_m = 0.45f;
    constexpr float k_cube_y_m = 0.90f;
    constexpr float k_goal_x_m = 0.61f;
    constexpr float k_goal_y_m = 1.50f;
    constexpr float k_dt_s = 0.005f;

    pose est_pose{};
    est_pose.timestamp_us = 0ULL;
    est_pose.seq = 0u;
    est_pose.x_m = 0.61f;
    est_pose.y_m = 0.25f;
    est_pose.angle_rad = k_half_pi;
    est_pose.speed_mps = 0.0f;
    est_pose.turn_rate_radps = 0.0f;
    est_pose.quality = 1.0f;

    pose_estimator est;
    est.init(est_pose, k_track_width_m, 0.0f, 0.0f);

    pose_history hist;
    hist.push(est_pose);

    scan_assembler asm_mod;
    asm_mod.set_lidar_extrinsics(k_lidar_x_m, 0.0f, 0.0f, 1.0f);

    deskew dk;
    dk.set_lidar_extrinsics(k_lidar_x_m, 0.0f, 0.0f, 1.0f);

    sonar_sample sonars[5]{};
    for (size_t i = 0u; i < 5u; ++i) {
        sonars[i].sensor_id = static_cast<uint8_t>(i);
        sonars[i].status = sample_status::no_echo;
        sonars[i].no_echo = true;
        sonars[i].stuck = false;
        sonars[i].range_m = 0.0f;
    }

    lidar_sector sec{};
    populate_sector_with_cube(sec, 0ULL, 50000ULL,
                              est_pose.x_m, est_pose.y_m, est_pose.angle_rad,
                              k_lidar_x_m, k_cube_x_m, k_cube_y_m);

    assembled_point rob_pts[perabot::config::tuning::max_sector_points]{};
    const size_t n_rob = asm_mod.assemble_sector(sec, hist, rob_pts, sec.point_count);
    assert(n_rob > 0u);

    deskewed_point world_pts[perabot::config::tuning::max_sector_points]{};
    const size_t n_world = dk.deskew_sector_to_trial_frame(sec, hist, world_pts, sec.point_count);
    assert(n_world == n_rob);

    float wx[perabot::config::tuning::max_sector_points]{};
    float wy[perabot::config::tuning::max_sector_points]{};
    bool wvalid[perabot::config::tuning::max_sector_points]{};
    for (size_t i = 0u; i < sec.point_count; ++i) {
        wx[i] = world_pts[i].x_world_m;
        wy[i] = world_pts[i].y_world_m;
        wvalid[i] = world_pts[i].valid;
    }

    map_snapshot raw_map{};
    init_occupancy(raw_map, 0.0f, 0.0f, 0.025f, 49u, 98u);
    update_occupancy_from_lidar(raw_map, wx, wy, wvalid, sec.point_count,
                                est_pose.x_m, est_pose.y_m, k_lidar_x_m, 0.0f, est_pose.angle_rad);
    update_occupancy_from_sonar(raw_map, sonars[0], est_pose);

    map_snapshot inflated{};
    inflate_occupancy(raw_map, inflated, 0.08f);

    astar_result plan = plan_astar_bounded(inflated, est_pose.x_m, est_pose.y_m,
                                           k_goal_x_m, k_goal_y_m, 20000u);
    assert(plan.found);
    assert(plan.path_len >= 2u);

    primitives prim;
    primitive_config pcfg{};
    pcfg.track_width_m = k_track_width_m;
    pcfg.max_linear_mps = 0.40f;
    pcfg.max_angular_radps = 2.00f;
    pcfg.linear_accel_mps2 = 1.20f;
    pcfg.angular_accel_radps2 = 4.00f;
    pcfg.dist_tolerance_m = 0.04f;
    pcfg.yaw_tolerance_rad = 0.05f;
    pcfg.lookahead_m = 0.10f;
    pcfg.default_timeout_us = 20000000ULL;
    prim.set_config(pcfg);

    governor gov;
    gov.set_limits(0.14f, 0.35f, 0.50f, 500000ULL);

    float wheel_pos_l_m = 0.0f;
    float wheel_pos_r_m = 0.0f;
    wheel_pi left_pi;
    wheel_pi right_pi;
    wheel_pi_gains gains{};
    gains.kp = 1.5f;
    gains.ki = 5.0f;
    gains.ks_v = 0.40f;
    gains.kv_v_per_mps = 6.0f;
    gains.ka_v_per_mps2 = 0.10f;
    gains.max_volts = 6.0f;
    gains.max_integrator_volts = 2.0f;
    gains.reverse_freeze_s = 0.04f;
    left_pi.set_gains(gains);
    right_pi.set_gains(gains);

    obstacle_summary test_obs = build_obstacle_summary(&sec, sonars, 50000ULL, 1u);
    wheel_target sample_des{};
    sample_des.issue_time_us = 100000ULL;
    sample_des.left_speed_mps = 0.25f;
    sample_des.right_speed_mps = 0.25f;
    sample_des.allow_low_clearance_approach = false;

    governor_status g_status{};
    test_obs.status = sample_status::ok;
    test_obs.min_front_range_m = 0.245f;
    test_obs.sector_valid[0] = true;
    test_obs.sector_min_range_m[0] = 0.245f;
    const wheel_target caution_cmd =
        gov.filter_target(sample_des, est_pose, test_obs, sonars, 100000ULL, 90000ULL, &g_status);
    assert(g_status.state == governor_state::caution);
    assert(caution_cmd.left_speed_mps < sample_des.left_speed_mps);

    test_obs.min_front_range_m = 0.10f;
    test_obs.sector_min_range_m[0] = 0.10f;
    const wheel_target stop_cmd =
        gov.filter_target(sample_des, est_pose, test_obs, sonars, 105000ULL, 90000ULL, &g_status);
    assert(g_status.state == governor_state::stop);
    assert(g_status.stop_latched);
    assert(std::fabs(stop_cmd.left_speed_mps) < 1e-5f);
    assert(std::fabs(stop_cmd.right_speed_mps) < 1e-5f);
    gov.clear_stop_latch();

    prim.start_follow_path(plan.path_x, plan.path_y, plan.path_len, 0.25f, 100000ULL);

    float sim_x = est_pose.x_m;
    float sim_y = est_pose.y_m;
    float sim_yaw = est_pose.angle_rad;
    float meas_l_mps = 0.0f;
    float meas_r_mps = 0.0f;
    int32_t l_cnt = 0;
    int32_t r_cnt = 0;

    primitive_output pout{};
    bool reached_goal = false;

    // 40 s budget: since 6a the LiDAR flags follow lidar_driver (0x01 = valid), so the obstacle summary sees the
    // cube, and the governor's direction-blind caution zone (anything within 35 cm -> down to 20 % speed) slows
    // the run. Before, every point here was skipped by build_obstacle_summary. Governor redesign pending.
    for (uint32_t tick = 1u; tick <= 8000u; ++tick) {
        const uint64_t now_us = 100000ULL + static_cast<uint64_t>(tick) * 5000ULL;

        if (tick % 50u == 0u) {
            populate_sector_with_cube(sec, now_us - 50000ULL, now_us,
                                      est_pose.x_m, est_pose.y_m, est_pose.angle_rad,
                                      k_lidar_x_m, k_cube_x_m, k_cube_y_m);
            const size_t nw = dk.deskew_sector_to_trial_frame(sec, hist, world_pts, sec.point_count);
            for (size_t i = 0u; i < nw; ++i) {
                wx[i] = world_pts[i].x_world_m;
                wy[i] = world_pts[i].y_world_m;
                wvalid[i] = world_pts[i].valid;
            }
            update_occupancy_from_lidar(raw_map, wx, wy, wvalid, nw,
                                        est_pose.x_m, est_pose.y_m, k_lidar_x_m, 0.0f,
                                        est_pose.angle_rad);
            inflate_occupancy(raw_map, inflated, 0.08f);
            const astar_result replan = plan_astar_bounded(inflated, est_pose.x_m, est_pose.y_m,
                                                           k_goal_x_m, k_goal_y_m, 20000u);
            if (replan.found && replan.path_len >= 2u) {
                plan = replan;
                prim.update_path(plan.path_x, plan.path_y, plan.path_len);
            }
        }

        pout = prim.step(est_pose, k_dt_s, now_us);
        if (pout.status == primitive_status::completed) {
            reached_goal = true;
            break;
        }
        assert(pout.status == primitive_status::running);

        pout.target.issue_time_us = now_us;
        const obstacle_summary live_obs = build_obstacle_summary(&sec, sonars, now_us, tick);
        const wheel_target safe_wt =
            gov.filter_target(pout.target, est_pose, live_obs, sonars, now_us, now_us - 10000ULL, &g_status);
        assert(g_status.state != governor_state::stop);

        const float v_l = left_pi.step(safe_wt.left_speed_mps, meas_l_mps, wheel_pos_l_m, k_dt_s);
        const float v_r = right_pi.step(safe_wt.right_speed_mps, meas_r_mps, wheel_pos_r_m, k_dt_s);
        assert(std::fabs(v_l) <= 6.0f && std::fabs(v_r) <= 6.0f);

        const float tau = 0.03f;
        const float alpha_plant = k_dt_s / (tau + k_dt_s);
        meas_l_mps += alpha_plant * (safe_wt.left_speed_mps - meas_l_mps);
        meas_r_mps += alpha_plant * (safe_wt.right_speed_mps - meas_r_mps);
        wheel_pos_l_m += meas_l_mps * k_dt_s;
        wheel_pos_r_m += meas_r_mps * k_dt_s;

        const float v_mid = 0.5f * (meas_l_mps + meas_r_mps);
        const float omega_actual = (meas_r_mps - meas_l_mps) / k_track_width_m;
        sim_x += v_mid * k_dt_s * std::cos(sim_yaw);
        sim_y += v_mid * k_dt_s * std::sin(sim_yaw);
        sim_yaw = perabot::core::wrap_angle_rad(sim_yaw + omega_actual * k_dt_s);

        l_cnt += static_cast<int32_t>(std::lround(meas_l_mps * k_dt_s * 1000.0f));
        r_cnt += static_cast<int32_t>(std::lround(meas_r_mps * k_dt_s * 1000.0f));

        est_pose = est.step(k_dt_s,
                            make_wheels(now_us, tick, l_cnt, r_cnt, meas_l_mps, meas_r_mps),
                            make_imu(now_us, tick, sim_yaw),
                            nullptr,
                            now_us);
        hist.push(est_pose);

        const float d_cube = std::hypot(sim_x - k_cube_x_m, sim_y - k_cube_y_m);
        assert(d_cube > 0.06f);
    }

    assert(reached_goal);
    const float goal_err = std::hypot(est_pose.x_m - k_goal_x_m, est_pose.y_m - k_goal_y_m);
    assert(goal_err <= 0.08f);

    std::printf("test_trial1_e2e passed: final_pose=(%.3f, %.3f) goal_err=%.3f m\n",
                est_pose.x_m, est_pose.y_m, goal_err);
    return 0;
}
