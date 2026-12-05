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

// Wheel model from the motor ID bench (5 Dec 2026, on the floor, tools/motor_fit.py, apps/l2_motor_id):
// Km 0.120 m/s per V (both wheels, both directions within 1 %), bias 0.78 V, Tm 118 ms.
// Feedforward (Harrison): ks = bias, kv = 1/Km, ka = Tm/Km.
inline constexpr float wheel_ff_ks = 0.78f;   // V: stiction, added in the direction of travel
inline constexpr float wheel_ff_kv = 8.32f;   // V per m/s
inline constexpr float wheel_ff_ka = 0.98f;   // V per m/s^2
// wheel_pi = Harrison's PD on position: kp on speed error (his Kd), ki on position error from counts (his Kp).
// His formulas (zeta 0.707, Td = Tm) give kp 58, ki 2268. Floor bench 4b-2 (5 Dec, log 20261205_090731):
//   kp 58: stable only with a 1-tick speed window (2 ticks -> oscillates), ~0.9 V jitter, reversals from noise.
//   kp 14.5 (x0.25) + ki 2268: same accuracy (end error <= 0.3 mm), 0.27 V jitter, no reversals -> chosen,
//   like his mazerunner, which also runs far less speed gain than the formula.
inline constexpr float wheel_pi_kp = 14.5f;   // V per m/s of speed error
inline constexpr float wheel_pi_ki = 2268.0f; // V per m of position error
// Position term limit (ki x position error). The target position is held within this of the wheel, so a blocked
// wheel cannot build up a lurch. 4 V = 1.8 mm at ki 2268.
inline constexpr float wheel_pi_max_integrator_volts = 4.0f;
inline constexpr float wheel_pi_reverse_freeze_s = 0.04f;
// motor_driver reverses a wheel (I2C direction handshake, one tick at 0 V) only for an opposite command bigger
// than this, about the stiction volts; a smaller one gives 0 V instead (it could not move the wheel anyway).
inline constexpr float motor_reverse_volts = 0.8f;
// encoders_driver speed = counts over the last N CTRL ticks (1..4). Fixed, so the loop delay never changes
// with speed (the old rule averaged 4 ticks below 20 counts/tick, ~0.4 m/s). Keep 1: every extra tick of
// delay costs phase margin (4b-2: window 2 made kp 58 oscillate). 1 count per tick = 19.8 mm/s of noise.
inline constexpr uint32_t encoder_speed_window_ticks = 1u;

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