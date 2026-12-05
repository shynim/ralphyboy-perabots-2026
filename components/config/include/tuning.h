#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::config::tuning {

// ---------------------------------------------------------------------------
// Power rail, motor & LiDAR motor control parameters
// ---------------------------------------------------------------------------
// Regulated motor supply (VM) is 8 V (N20 motors are rated 6 V); duty = volts / motor_rail_volts.
inline constexpr float motor_rail_volts = 8.0f;
inline constexpr float max_motor_volts = 6.0f;
inline constexpr float max_wheel_speed_mps = 0.70f;
inline constexpr float dir_change_hysteresis = 0.05f;
inline constexpr float motor_slew_volts_per_s = 24.0f;

inline constexpr float wheel_ff_ks = 0.45f;
inline constexpr float wheel_ff_kv = 6.5f;
inline constexpr float wheel_ff_ka = 0.25f;
inline constexpr float wheel_pi_kp = 1.2f;
inline constexpr float wheel_pi_ki = 8.0f;

inline constexpr float lidar_target_rpm = 250.0f;
inline constexpr float lidar_motor_init_duty = 0.50f;
inline constexpr float lidar_motor_pi_kp = 0.003f;
inline constexpr float lidar_motor_pi_ki = 0.001f;
inline constexpr float lidar_motor_pi_period_s = 0.020f;
inline constexpr float lidar_min_range_m = 0.15f;
inline constexpr float lidar_max_range_m = 6.00f;

// ---------------------------------------------------------------------------
// Motion primitives & safety governor limits
// ---------------------------------------------------------------------------
inline constexpr float cruise_speed_mps = 0.20f;
inline constexpr float piece_approach_speed_mps = 0.10f;
inline constexpr float degraded_speed_cap_mps = 0.10f;
inline constexpr float max_accel_mps2 = 0.50f;
inline constexpr float max_turn_rate_radps = 2.00f;
inline constexpr float turn_heading_tol_rad = 0.02617994f;  // ~1.5 deg
inline constexpr float pursuit_lookahead_min_m = 0.08f;
inline constexpr float pursuit_lookahead_max_m = 0.12f;
inline constexpr float wall_follow_target_m = 0.07f;
inline constexpr float governor_braking_mps2 = 1.00f;
inline constexpr float governor_stop_margin_m = 0.02f;
inline constexpr float board_neighbor_swing_limit_m = 0.115f;

// ---------------------------------------------------------------------------
// Estimation & perception thresholds
// ---------------------------------------------------------------------------
inline constexpr float pose_corr_max_step_m = 0.005f;     // 5 mm per tick
inline constexpr float pose_corr_max_step_rad = 0.00872665f;  // ~0.5 deg per tick
inline constexpr float imu_slip_rate_diff_radps = 0.60f;
inline constexpr float wall_line_min_dist_m = 0.09f;
inline constexpr float sonar_min_range_m = 0.02f;
inline constexpr float sonar_max_range_m = 0.30f;    // trusted range; longer echoes are reported as no_echo
inline constexpr uint32_t qtr_max_pulse_us = 2500u;
inline constexpr uint8_t qtr_junction_confirm_sweeps = 3u;
inline constexpr uint8_t maze_wall_vote_threshold = 3u;
inline constexpr float colour_match_max_dist = 0.25f;
inline constexpr uint8_t colour_agree_count_req = 2u;

// ---------------------------------------------------------------------------
// Fault thresholds, progress guards & buffer capacities
// ---------------------------------------------------------------------------
inline constexpr uint8_t i2c_max_consecutive_faults = 3u;
inline constexpr uint8_t ctrl_max_late_cycles_cap = 3u;
inline constexpr uint8_t sonar_max_wall_misses = 10u;
inline constexpr uint8_t sonar_max_consecutive_bad = 3u;  // stuck/no-response pings in a row -> health_failed
inline constexpr float lidar_weak_valid_ratio = 0.30f;
inline constexpr float lidar_max_bad_pkt_ratio = 0.10f;
inline constexpr float lidar_rpm_min_ok = 230.0f;
inline constexpr float lidar_rpm_max_ok = 270.0f;
inline constexpr float stall_min_speed_ratio = 0.25f;
inline constexpr float line_lost_max_travel_m = 0.05f;
inline constexpr float progress_min_dist_m = 0.10f;
inline constexpr float min_stack_free_ratio = 0.25f;

inline constexpr size_t pose_history_capacity = 256u;
inline constexpr size_t max_sector_points = 120u;
inline constexpr size_t max_sector_packets = 30u;
inline constexpr size_t max_path_points = 128u;
inline constexpr size_t max_grid_cells = 4900u;  // 49 x 98 = 4802
inline constexpr size_t log_record_bytes = 64u;
inline constexpr size_t log_payload_bytes = 48u;
inline constexpr size_t task_log_ring_capacity = 128u;
inline constexpr uint16_t telem_udp_port = 47269u;  // robot and PC both use this port
inline constexpr uint32_t telem_ctrl_decimation = 2u;  // CTRL snapshot every 2nd tick = 100 Hz

}  // namespace perabot::config::tuning