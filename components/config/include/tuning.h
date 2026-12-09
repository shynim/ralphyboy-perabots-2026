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
inline constexpr float turn_heading_tol_rad = 0.00872665f;  // 0.5 deg (4c-2b: 1 deg let turns park 0.7 deg over)
// Profiled drive / turn primitives (step 4c-2): IMU heading feedback on top of the wheel loops.
inline constexpr float turn_accel_radps2 = 6.0f;          // wheel accel = 6 x track/2 = 0.36 m/s^2
inline constexpr float heading_kp_per_s = 8.0f;           // rad/s per rad: ~0.13 s to halve a heading error
inline constexpr float max_heading_corr_radps = 1.0f;     // wheel speed difference <= 1.0 x track = 0.12 m/s
// Drive line hold (4c-2b): 10 rad/m = lean 0.57 deg per mm off the line; at 0.3 m/s an offset halves in ~0.25 s
// (kept slower than the heading loop above). Lean limited to 3 deg.
inline constexpr float line_kp_rad_per_m = 10.0f;
inline constexpr float max_line_corr_rad = 0.05236f;
inline constexpr float primitive_settle_s = 0.15f;        // still/in tolerance this long before 'completed'
inline constexpr float primitive_finish_timeout_s = 1.0f; // after the profile; a turn then ends timed_out
// Path following (step 5, path_follower::track): lookahead grows from min (slow, bends) to max (cruise).
// 5 cm at bends keeps the cut on a 30 deg bend to a few mm. Sharper corners are stops + turn on the spot
// (rounding a 45 deg corner cut it by 13-20 mm in the sim, more than the ~1-1.5 cm left after the 9 cm inflation;
// the rulebook scores collisions, not time).
inline constexpr float pursuit_lookahead_min_m = 0.05f;
inline constexpr float pursuit_lookahead_max_m = 0.12f;
inline constexpr float path_max_lat_accel_mps2 = 0.5f;    // v^2 x curvature
inline constexpr float path_goal_gain_per_s = 4.0f;       // last cm: v <= 4 x distance left
inline constexpr float path_goal_tol_m = 0.003f;          // done this close to the goal / a sharp corner
inline constexpr float path_sharp_corner_rad = 0.5236f;   // 30 deg over +-5 cm chords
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
inline constexpr float sonar_max_range_m = 0.60f;    // listening range (8a+: mapping + slow-down); longer = no_echo
inline constexpr float sonar_start_fix_max_m = 0.30f;  // the START fix models echoes this far only (cubes beyond)
inline constexpr float sonar_half_beam_rad = 0.26f;  // ~15 deg: the first echo comes from the nearest surface in this cone
inline constexpr float sonar_half_beam_lo_rad = 0.17f;  // the real beam is not measured: the START fix allows
inline constexpr float sonar_half_beam_hi_rad = 0.35f;  // 10-20 deg half beam
// Ultrasonic filter + fusion (8a+, perception::sonar_filter / fuse_sonar_echo). One echo is never trusted: it must
// agree with the previous ones (range change explained by the robot's own motion along the beam).
inline constexpr float sonar_agree_m = 0.03f;          // consecutive echoes this close (after motion) agree
inline constexpr uint8_t sonar_confirm_count = 3u;     // ... this many in a row = a confirmed echo
inline constexpr float sonar_fuse_near_m = 0.35f;      // confirmed echoes up to here: full weight on the map
inline constexpr float sonar_box_max_m = 0.25f;        // ... up to here they count like the LiDAR (cube faces): the
                                                       // beam is <= +-6.5 cm wide there, and on axis for a face
inline constexpr int16_t sonar_fuse_weight_box = 5;    // <= sonar_box_max_m: one confirmed echo marks the cell
inline constexpr int16_t sonar_fuse_weight_near = 2;
inline constexpr int16_t sonar_fuse_weight_far = 1;    // farther: wide arc, half the weight
inline constexpr int16_t sonar_lidar_free_evidence = -3;  // a cell the LiDAR saw through 3+ times is free
inline constexpr uint32_t qtr_max_pulse_us = 2500u;
// Line position, as Pololu QTRSensors readLineBlack: calibrated 0..1 per channel (1 = black); below the noise level a
// channel is ignored, the line is "seen" when one channel reaches on_line. Calibration: each channel's max - min must
// reach min_range (else that channel saw no black / no white during the sweep).
inline constexpr float qtr_noise_frac = 0.05f;        // library 50 / 1000
inline constexpr float qtr_on_line_frac = 0.20f;      // library 200 / 1000
inline constexpr uint16_t qtr_min_range_us = 300u;
inline constexpr uint64_t qtr_sweep_max_us = 10000000ull;  // a calibration sweep stops itself after 10 s
inline constexpr uint8_t qtr_junction_confirm_sweeps = 3u;
// Task 3 line events (perception/line_events.h, 9 Dec). Pitch 9.5 mm: a 20 mm line darkens 2-3 channels.
inline constexpr float qtr_dark_frac = 0.50f;          // a channel above this (calibrated 0..1) is dark
inline constexpr uint8_t qtr_wide_channels = 4u;       // this many dark, touching an end channel = a branch / crossing
inline constexpr float line_jct_open_m = 0.006f;       // wide this long before it counts (one noisy read never does)
inline constexpr float line_jct_after_m = 0.020f;      // past the crossing line: then a line ahead or not (straight)
                                                       // (short: at 0.20 m/s the stop needs 4 cm of the 9.8 left)
inline constexpr float line_jct_area_m = 0.045f;       // wide this long = a dark area (a coloured square), not a line
inline constexpr float line_end_white_m = 0.020f;      // all white this long = the line ended (or was lost)
// Corner fallback (9 Dec: a left corner read as a line end when the line was ~1 cm toward the branch side, so only 3
// channels went dark): >= this many dark touching an end channel = a branch hint; the line vanishing within
// line_hint_memory_m of a hint = a corner / T to that side, not an end.
inline constexpr uint8_t qtr_hint_channels = 3u;
inline constexpr float line_hint_memory_m = 0.040f;
inline constexpr float line_jct_width_m = 0.020f;      // rulebook black line width: the junction centre is half past
// Piece approach (expect_square): the black line in the middle ends in the coloured square, where all 8 channels
// read alike (user, 9 Dec). Alike = max - min of the calibrated reads below this, for line_square_confirm_m.
inline constexpr float qtr_square_spread = 0.30f;
inline constexpr float line_square_confirm_m = 0.003f;
inline constexpr float pick_approach_mps = 0.05f;      // stops ~3 mm past the edge (0.5 m/s^2)
// Task 3 line follow (control/primitives follow_line): pure pursuit to the sensed line point at the QTR row.
inline constexpr float line_follow_mps = 0.20f;  // 0.15 worked 9 Dec; faster on request
inline constexpr float line_pp_gain = 1.0f;            // 1 = damping ~0.7 (linearised: s^2 + 2k v/L s + 2k v^2/L^2)
inline constexpr uint8_t maze_wall_vote_threshold = 3u;
// Trial 2 maze, from the step 2 bench (7 Dec, log 20261207_154630 + tape): white walls.
// Sonars F / L / R all read ~10 mm short (L + R + 100 mm = 225 vs 245 tape; F 415 vs 425 tape from the axle): add this.
inline constexpr float maze_sonar_bias_m = 0.010f;
// LiDAR walls / openings only this close (user, 7 Dec): it saw past a wall 1.64 m away to something 2.68 m away.
// At 0.43 m it read +4 mm vs the tape (0.9 %).
inline constexpr float maze_lidar_max_m = 0.80f;
// A beam passing through an edge says "open" only this close: a beam that rises over a 10 cm wall (scan plane 7.8 cm,
// the LiDAR tips up slightly: forward walls vanished from ~0.75 m on 7 Dec) must not open a real wall.
inline constexpr float maze_lidar_open_max_m = 0.60f;
// Of the brightest signature (perception/tiles). 9 Dec: good reads lie 0-2 % from their surface (up to 6 % with a
// late "off": the LDR still falling), the closest two surfaces (floor, blue) 10 % apart, an uncalibrated surface 11 %
// from the nearest.
inline constexpr float colour_match_max_dist = 0.07f;
inline constexpr float colour_sep_low = 0.08f;  // calibration warns below this (two surfaces this close: retake)
inline constexpr uint8_t colour_led_level = 255u;   // sensor LED brightness while reading (of 255)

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
// Occupancy evidence map (step 6a, perception::occupancy_grid / map_builder). A return adds hit, a ray passing
// through removes miss; occupied at >= occupied_evidence (2 returns), free once seen at <= 0.
inline constexpr int16_t map_hit_evidence = 3;
inline constexpr int16_t map_miss_evidence = 1;
inline constexpr int16_t map_occupied_evidence = 5;
inline constexpr int16_t map_evidence_max = 30;          // a solid cube needs ~30 clear rays to fade
inline constexpr int16_t map_evidence_min = -10;
// 6b-4 (5 Dec): the scan plane (7.8 cm) is ~2 cm under the 10 cm cube tops and slightly tilted: past ~0.6 m beams
// pass over black cubes and the wall echo behind cleared a mapped cube away. Trust close range only: hits within
// 0.6 m (black cubes echoed to 0.60-0.63 m), further returns clear only up to 0.6 m. Was 1.5.
// Trial 1 v2 (6 Dec, after calibration A: black faces echo only face-on, the LiDAR never invents points): only
// returns within 0.5 m of the LiDAR make obstacles (user: a small, sure scanning area).
inline constexpr float map_max_range_m = 0.50f;          // further returns only clear, up to this
// LiDAR noise filter (map_builder, 7 Dec: a lone ghost cell, seen every turn while still, latched as an obstacle):
// keep a return only if 2 of its 4 nearest beams (1 deg apart) agree within max(2 cm, 5 % of the range). A face
// seen at 60 deg off square at 0.5 m changes 1.5 cm per degree, so real faces pass.
inline constexpr uint8_t lidar_min_support = 2u;
inline constexpr float lidar_support_tol_m = 0.02f;
inline constexpr float lidar_support_tol_rel = 0.05f;
// Ultrasonic mapping (perception::sonar_placer, calibration B): echoes up to here only; a point is placed only when
// pings from different headings agree on one flat face or one corner (the echo is the perpendicular distance to a
// face within ~+-40 deg of the axis, not the range along the axis).
inline constexpr float sonar_map_max_m = 0.15f;
inline constexpr float sonar_hear_half_rad = 0.733f;     // 42 deg: a face is heard this far off the axis (calib B 37-43)
// Sonar growth (perception::sonar_grow, 7 Dec): a repeated echo (sonar_grow_min_streak pings agree), driving or still,
// whose point on the axis is within sonar_grow_max_m of an obstacle the map already has grows it out to that point
// (never from nothing, never shrinks). A cell needs map_occupied_evidence / sonar_grow_weight echoes (2).
inline constexpr float sonar_grow_max_m = 0.06f;
inline constexpr float sonar_grow_wall_tol_m = 0.025f;
inline constexpr uint8_t sonar_grow_min_streak = 2u;
inline constexpr int16_t sonar_grow_weight = 3;
// 7a (5 Dec): rays grazing a BLACK cube's edge return the wall behind (no cube echo to fight back) and ate a mapped
// cube in 6b-4 (6 cells -> 3, front face gone). Trial 1 cubes are fixed: once a cell is occupied, rays do not clear it.
inline constexpr bool map_latch_occupied = true;
inline constexpr float map_ray_keep_m = 0.04f;           // rays do not clear cells this close to their return
inline constexpr float map_max_turn_rate_radps = 1.0f;   // no mapping while turning faster (timing error)
// LiDAR point time vs pose time, step 6b-2 spin test (5 Dec, tools/lidar_timing.py): CCW +18.9, CW +17.5 ms. Positive:
// the pose heading (BNO085) lags the real one by more than the LiDAR stamps lag; map_builder samples the pose later.
inline constexpr int32_t lidar_point_time_offset_us = 18200;
inline constexpr float stall_min_speed_ratio = 0.25f;
inline constexpr float line_lost_max_travel_m = 0.05f;
inline constexpr float progress_min_dist_m = 0.10f;
inline constexpr float min_stack_free_ratio = 0.25f;

inline constexpr size_t pose_history_capacity = 256u;
inline constexpr size_t max_sector_points = 120u;
inline constexpr size_t max_sector_packets = 30u;
// A path across the Trial 1 field (2.44 m, winding between cube rows) is 150+ A* cells of 25 mm.
inline constexpr size_t max_path_points = 256u;
inline constexpr size_t max_grid_cells = 5000u;  // Trial 1: 50 x 99 = 4950 (geometry.h)
inline constexpr size_t log_record_bytes = 64u;
inline constexpr size_t log_payload_bytes = 48u;
inline constexpr size_t task_log_ring_capacity = 128u;
inline constexpr uint16_t telem_udp_port = 47269u;  // robot and PC both use this port
inline constexpr uint16_t ota_http_port = 8032u;     // debug builds: OTA upload server (tools/ota.py)
inline constexpr uint32_t telem_ctrl_decimation = 2u;  // CTRL snapshot every 2nd tick = 100 Hz

// Arm servo positions (MG90S pulse widths): the defaults until the arm calibration saves its own (NVS "arm_cal").
// Reset to the centre 9 Dec (user: calibrate from the beginning; the grip pushed on its stop at 1380). Measured 7 Dec:
// grip retracted 1380 / gripped 1800, lift down 1650 / neutral 1260 / up 990. Lift up blocks the LiDAR.
inline constexpr uint16_t servo_grip_retracted_us = 1500u;
inline constexpr uint16_t servo_grip_gripped_us = 1500u;
inline constexpr uint16_t servo_lift_down_us = 1500u;
inline constexpr uint16_t servo_lift_neutral_us = 1500u;
inline constexpr uint16_t servo_lift_up_us = 1500u;

}  // namespace perabot::config::tuning