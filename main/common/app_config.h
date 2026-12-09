// Trial 1 bench constants (task periods, sequence timing, speeds, field, sonar safety, recovery). Robot-wide
// values (pins, geometry, tuning, timing) stay in components/config; these are the bench's own choices.
#pragma once

#include <cstddef>
#include <cstdint>

#include "board_solver.h"
#include "geometry.h"
#include "pins.h"
#include "sdkconfig.h"
#include "telem.h"
#include "timing.h"
#include "tuning.h"
#include "units.h"

namespace perabot::app {

namespace pins = perabot::config::pins;
namespace geometry = perabot::config::geometry;
namespace timing = perabot::config::timing;
namespace tuning = perabot::config::tuning;
namespace core = perabot::core;

inline constexpr const char* k_tag = "l2_trial1";
inline constexpr uint32_t k_ctrl_period_ms = 5u;
inline constexpr uint32_t k_io_wait_ms = 5u;              // SENSOR_IO also wakes on its own every 5 ms
inline constexpr uint64_t k_ctrl_late_us = 6000ull;
inline constexpr uint64_t k_io_late_us = 10000ull;
inline constexpr uint32_t k_imu_period_ms = 5u;           // RVC sends every 10 ms; polling at 5 ms keeps timestamps tight
inline constexpr uint64_t k_imu_late_us = 10000ull;
inline constexpr size_t k_imu_uart_rx_bytes = 1024u;
inline constexpr uint32_t k_lidar_period_ms = 5u;
inline constexpr uint64_t k_lidar_late_us = 10000ull;
inline constexpr size_t k_lidar_uart_rx_bytes = 2048u;
inline constexpr uint32_t k_percept_period_ms = 5u;
inline constexpr uint64_t k_percept_late_us = 20000ull;
inline constexpr uint32_t k_glitch_filter_ns = 1000u;
inline constexpr uint8_t k_mcp_gpiob_reg = 0x13u;         // MCP23017 GPIOB: touch buttons B6/B7 (pins::mcp_btn_*)
inline constexpr size_t k_sonars = geometry::sonar_count;

#if defined(CONFIG_PERABOT_TELEM_WIFI)
inline constexpr const char* k_ssid = CONFIG_PERABOT_TELEM_WIFI_SSID;
inline constexpr const char* k_password = CONFIG_PERABOT_TELEM_WIFI_PASSWORD;
#else
inline constexpr const char* k_ssid = "";
inline constexpr const char* k_password = "";
#endif

// ---- run sequence
inline constexpr uint64_t k_first_rest_us = 2000000ull;  // after the LiDAR is up: hands off before anything starts
inline constexpr uint64_t k_btn2_tap_max_us = 600000ull;     // released sooner = a tap (next task)
inline constexpr uint64_t k_btn2_hold_us = 1000000ull;       // held this long = confirm
inline constexpr uint64_t k_spinup_min_us = 1500000ull;      // LiDAR motor on -> at least this before the run starts
inline constexpr uint64_t k_spinup_timeout_us = 10000000ull; // rpm still out of band: give up, back to idle
inline constexpr uint8_t k_task_count = 3u;                  // button 2 taps cycle 1..3: the 3 trials
// Task 3 board run (ctrl_trial3.cpp, planning/board_solver.h). Clues for now: this test set (user, 9 Dec), not
// Task 2's NVS. {blue tiles, green tiles, right turns, left turns}: figure 1's (3 2 5 4) -> blue side, win 7.
inline constexpr planning::board_clues k_board_test_clues = {3u, 2u, 5u, 4u};
inline constexpr bool k_green_left = true;          // at the collection crossing, heading to the board (home + rulebook)
// Grid until measured on the way (junction to junction): rulebook cells 30 across x 40 deep.
inline constexpr float k_board_half_w_m = 0.15f;
inline constexpr float k_board_depth_m = 0.40f;
inline constexpr float k_end_axle_in_m = 0.125f;    // END square 25 cm: the axle stops this far past its edge
inline constexpr uint64_t k_line_follow_timeout_us = 30000000ull;
inline constexpr float k_line_follow_max_m = 3.0f;       // one follow never drives farther than this
inline constexpr float k_line_turn_radps = 2.2f;    // Task 3 turns and the follower's steering cap (use_board_limits)
inline constexpr float k_line_search_rad = 0.35f;        // no line after a turn: sweep +-20 deg
inline constexpr float k_line_found_m = 0.015f;          // the line counts as found this close to the row centre
inline constexpr uint64_t k_line_move_timeout_us = 5000000ull;
// Pickup (no rear sensor): a lowercase program letter = take that way, then follow slowly to a piece. At the square
// edge: stop, back off, turn 180, lower + open, reverse until the piece centre (5 cm past the edge, square 10 cm)
// is k_pick_grip_depth_m behind the axle + push, grip, lift neutral, follow the line forward.
inline constexpr float k_pick_backoff_m = 0.06f;
inline constexpr float k_pick_square_half_m = 0.05f;
inline constexpr float k_pick_grip_depth_m = 0.080f;  // piece centre behind the axle when held: GUESS, tune
inline constexpr float k_pick_push_m = 0.010f;        // reverse this much more: the piece presses into the jaws
inline constexpr float k_pick_mps = 0.08f;
// Task 3: the grip opens and closes fast (a slow glide looked like leaving before the grip, 9 Dec), then the robot
// holds this long before the next step.
inline constexpr float k_grip_close_us_per_s = 3000.0f;
inline constexpr uint64_t k_pick_grip_hold_us = 1000000ull;  // after the grip opens / closes (no feedback: margin)
inline constexpr uint64_t k_pick_lift_hold_us = 500000ull;   // after a lift move
inline constexpr uint64_t k_place_open_hold_us = 400000ull;  // place: after the grip snaps open
inline constexpr uint8_t k_calib_count = 3u;  // button 1 taps cycle: 1 colour, 2 line (ctrl_calib.cpp), 3 arm (ctrl_servo.cpp)
// Arm calibration (MG90S): pulse widths, 1500 us = 90 deg.
inline constexpr uint8_t k_servo_poses = 5u;                 // grip retracted / gripped, lift down / neutral / up
inline constexpr uint16_t k_servo_centre_us = 1500u;
inline constexpr uint16_t k_servo_min_us = 600u;             // jog limits, inside the servo's own range
inline constexpr uint16_t k_servo_max_us = 2400u;
inline constexpr int k_servo_step_us = 30;                   // one tap, ~3 deg
inline constexpr float k_servo_slew_us_per_s = 400.0f;       // servos glide to a target (~40 deg/s), no jumps
inline constexpr float k_servo_slew_task_us_per_s = 1000.0f; // Task 3 arm moves (~100 deg/s): smooth, not slow (user)
inline constexpr uint64_t k_arm_seq_dwell_us = 400000ull;    // test sequence: wait this long at each position
// Trial 1 v2 start: out of START on an arc (no turn on the spot near the walls: the open gripper sweeps 12.7 cm),
// then one slow spin about 31 cm / 46 cm from the start walls, where each black wall is seen face-on within 0.5 m.
inline constexpr float k_exit_straight_m = 0.06f;
inline constexpr float k_exit_arc_r_m = 0.30f;           // right turn radius: the rear-left corner keeps >= 3.5 cm
inline constexpr float k_exit_arc_rad = 1.0472f;         // 60 deg
inline constexpr float k_exit_tail_m = 0.04f;
inline constexpr float k_exit_step_m = 0.02f;            // path point spacing
inline constexpr uint64_t k_locate_wait_us = 5000000ull; // PLAN's answer (fits take < 1 s)
inline constexpr uint64_t k_map_still_us = 1000000ull;   // mapping still before the first move
inline constexpr uint64_t k_look_wait_us = 2000000ull;
inline constexpr uint64_t k_settle_us = 1000000ull;
inline constexpr float k_drive_mps = 0.12f;              // slow: more pings per cm, gentler stops (user, 6 Dec)
inline constexpr float k_exit_mps = 0.07f;
inline constexpr float k_door_mps = 0.10f;
inline constexpr float k_turn_radps = 0.6f;              // corners; + heading correction stays well under the 1.0 map gate
inline constexpr float k_spin_radps = 0.5f;              // look-around spins: slow, more LiDAR and sonar per degree
inline constexpr float k_recover_mps = 0.05f;            // recovery moves
inline constexpr float k_recover_turn_radps = 0.4f;
inline constexpr float k_wiggle_rad = 0.1745f;           // no escape found: turn 10 deg toward the open side and ask again
inline constexpr uint64_t k_recover_still_us = 600000ull;  // stopped this long before asking (fresh sonar pings)
inline constexpr uint64_t k_escape_wait_us = 2000000ull;
inline constexpr uint8_t k_max_loc_tries = 2u;           // start spins for the wall fix, then go on from the guess
// Rerouting turns only where it needs to look (no blind 360): a new path that leaves more than this off the nose is
// faced first with a slow turn, then the robot waits so the front sonars confirm the way before it drives.
inline constexpr float k_aim_min_rad = 0.7854f;          // = the tracker's own turn-on-the-spot threshold (path_follower)
inline constexpr uint64_t k_aim_dwell_us = 600000ull;    // 3 front pings / 2 side-front pings agree in this
inline constexpr float k_scan_half_rad = 0.7854f;        // plans keep failing: sweep the front sonars +-45 deg toward the goal
static_assert(k_turn_radps < tuning::map_max_turn_rate_radps, "turns would stop the mapping");
inline constexpr float k_spin_rad = 2.0f * core::k_pi;
inline constexpr uint64_t k_move_timeout_us = 10000000ull;
inline constexpr uint64_t k_path_timeout_us = 40000000ull;
inline constexpr uint64_t k_spin_timeout_us = 20000000ull;  // 7 s of profile + margin
inline constexpr uint64_t k_plan_wait_us = 3000000ull;    // CTRL gives up on a plan after this

// Trial 1 field (geometry.h): plan to the approach point, then straight through the door to the goal.
inline constexpr float k_approach_x_m = geometry::trial1_approach_x_m;
inline constexpr float k_goal_x_m = geometry::trial1_goal_x_m;
inline constexpr float k_goal_y_m = geometry::trial1_goal_y_m;
inline constexpr uint64_t k_replan_gap_us = 400000ull;    // at most one replan per this
inline constexpr uint32_t k_plan_period_ms = 20u;
inline constexpr uint32_t k_astar_budget = 8000u;         // expanded nodes (4950 cells)
inline constexpr float k_unknown_penalty = 0.05f;
// Keep-away: cells within this of the margin's edge cost up to (1 + weight) x; the path stays ~7 + 8 = 15 cm (centre
// to box) where the gap allows and squeezes to the 7 cm margin only where it must.
inline constexpr float k_keep_comfort_m = 0.08f;
inline constexpr float k_keep_weight = 3.0f;          // A*: unknown cells cost 5 % more than free (explore)
inline constexpr float k_escape_max_m = 0.12f;            // a start inside the margin backs out to a free cell this close
inline constexpr float k_point_step_m = 0.025f;
inline constexpr uint64_t k_map_send_period_us = 1000000ull;  // type 47 (completed map) from PLAN

inline constexpr float k_cell_m = geometry::trial1_grid_cell_m;
inline constexpr float k_origin_x_m = geometry::trial1_grid_origin_x_m;
inline constexpr float k_origin_y_m = geometry::trial1_grid_origin_y_m;
inline constexpr uint8_t k_cols = geometry::trial1_grid_cols;
inline constexpr uint8_t k_rows = geometry::trial1_grid_rows;
static_assert(static_cast<size_t>(k_cols) * k_rows <= tuning::max_grid_cells, "map too big");
static_assert(k_cols <= core::k_telem_map_row_cells, "map row too wide for a record");
// A sector is used once the pose at its newest point's time + offset exists: CTRL writes a pose every 5 ms.
inline constexpr uint64_t k_pose_margin_us = 10000ull;
inline constexpr uint64_t k_snapshot_period_us = 2000000ull;  // map rows to telemetry (the Bench view)
inline constexpr uint64_t k_plan_snap_period_us = 200000ull;  // map snapshots to PLAN
inline constexpr uint16_t k_rows_per_tick = 8u;          // map rows sent per PERCEPT tick
inline constexpr size_t k_sector_queue = 4u;
inline constexpr float k_no_slew_duty_per_s = 1000.0f;   // wheel_pi owns the voltage; no extra filter in the driver

// Localisation: standing scan points (robot frame) kept in PSRAM, the corner fit reads them all.
inline constexpr size_t k_loc_points = 8000u;
inline constexpr float k_loc_max_range_m = 3.0f;
inline constexpr size_t k_sonar_keep = 16u;               // pings per sonar kept for the START fix (median)

// Trial 1 v2 mapping (PERCEPT).
inline constexpr float k_far_show_m = 2.5f;               // LiDAR points beyond the mapped range: shown up to this
// A placed sonar point is an obstacle at once: the placer already needs 4 agreeing pings from different headings
// (run 7 Dec 135021: two placements on one box landed in different cells, so neither counted).
inline constexpr int16_t k_sonar_place_weight = tuning::map_occupied_evidence;
// Ultrasonic mapping and safety.
inline constexpr float k_sonar_map_max_turn_radps = 0.5f;
// Trial 1 v2 probe: a confirmed F / FL / FR echo this close (sensor to face) while driving: stop and turn +-50 deg
// so sonar_placer can place it (it maps an echo only from a turn), then replan. The same spot twice: a no-go mark.
// Below the path's 7 cm margin (run 6 Dec 23:05: at 12 cm a path skirting a mapped box probed it again and
// again): F hears a face ahead; FL / FR (angled) hear the corners of boxes beside the path at ~7 cm, so less.
inline constexpr float k_probe_m_by[3] = {0.08f, 0.06f, 0.06f};  // F, FL, FR
inline constexpr float k_exit_stop_m = 0.12f;              // leaving START: an echo this close -> fix spin there
inline constexpr float k_probe_half_rad = 0.8727f;        // 50 deg: covers a face's whole +-42 deg hearing window
inline constexpr float k_probe_same_spot_m = 0.08f;
inline constexpr float k_sonar_turn_guard_m = 0.035f;     // ... any front / side echo this close during a recovery turn
inline constexpr uint8_t k_sonar_stop_streak = 2u;        // pings in a row that agree (one spike never stops the robot)
inline constexpr float k_sonar_slow_from_m = 0.35f;       // front echo nearer than this: drive slower ...
inline constexpr float k_sonar_slow_min = 0.35f;          // ... down to this fraction of the speed at the stop distance
inline constexpr uint32_t k_sonar_fresh_ms = 200u;           // stop / guard decisions: newest ping only
// Slow-down: the side-front sonars ping every 300 ms, so an echo is held until the sensor's next ping (it dropped
// out between pings with the 200 ms window: 6 Dec run, speed jumped 0.12 <-> 0.05 every 0.3 s). The factor then moves
// at a limited rate: down fast enough to brake, up gently.
inline constexpr uint32_t k_sonar_hold_ms = static_cast<uint32_t>(timing::stale_sonar_us / 1000ull);
inline constexpr float k_slow_down_per_s = 2.0f;         // 1 -> 0.35 in ~0.33 s (0.12 m/s: ~0.24 m/s^2)
inline constexpr float k_slow_up_per_s = 0.5f;           // 0.35 -> 1 in ~1.3 s
inline constexpr float k_sonar_stop_min_remaining_m = 0.15f;  // not at the very end (the door is open there)
// Getting unstuck.
inline constexpr size_t k_trail_n = 64u;                  // CTRL's own track, a point every 2 cm (backing up follows it)
inline constexpr float k_trail_step_m = 0.02f;
inline constexpr float k_back_max_m = 0.15f;
inline constexpr size_t k_max_nogo = 12u;                 // no-go marks where the robot got stuck (kept for the run)
inline constexpr float k_nogo_ahead_m = 0.13f;            // ... this far ahead of it
inline constexpr float k_nogo_radius_m = 0.04f;
// A plan whose sharp corner has too little room to turn: that corner is blocked for A* and it searches again, up to
// this many times per margin level (A* and the turn check agree before CTRL gets a path).
inline constexpr size_t k_max_turn_blocks = 6u;
inline constexpr float k_turn_block_radius_m = 0.04f;
inline constexpr size_t k_max_trusted = 16u;              // completed cubes kept for the run
inline constexpr uint16_t k_escape_points = 400u;

// ---- Task 2 (Trial 2) cell moves, step 4.
inline constexpr float k_maze_mps = 0.25f;           // straight (7 Dec: 0.12 ran +-13 mm off the centreline)
inline constexpr float k_maze_turn_radps = 1.5f;     // turns on the spot, and the curve limit (use_maze_limits):
                                                     // arcs ~0.13 m/s (2.0 entered at 0.24 and swung, 7 Dec)
inline constexpr float k_maze_lat_accel_mps2 = 0.5f;  // v^2 / r in the corner arcs
// A turn is done within 1.5 deg (Trial 1's 0.5 deg made the robot creep back and forth at the end of maze turns, 7 Dec;
// the path follower holds the corridor line anyway).
inline constexpr float k_maze_yaw_tol_rad = 0.026f;
inline constexpr float k_maze_sharp_rad = 1.75f;     // ~100 deg: a corner arc (72 deg over +-5 cm) is followed, not stopped on
// Corner arcs: radius 9 cm, tangent to both centrelines; the robot (<= 94 mm from the axle) keeps >= 2.5 cm from the
// outer walls (as on the straight) and ~3 cm from the inner corner post.
inline constexpr float k_maze_arc_r_m = 0.09f;
inline constexpr uint16_t k_maze_max_cells = 90u;             // a stuck explorer stops after this many cells
inline constexpr uint64_t k_maze_look_us = 2000000ull;        // facing an unknown edge: then it is taken as a wall
// In a dead end: colour reads (~0.73 s each) until one is clear (margin >= k_tile_clear_margin) or two agree, at most
// k_tile_max_reads, or k_maze_colour_max_us.
inline constexpr uint8_t k_tile_max_reads = 3u;
inline constexpr float k_tile_clear_margin = 0.08f;  // 9 Dec: one read gives 10-21 % on the papers
inline constexpr float k_tile_agree_margin = 0.04f;  // two agreeing reads count only this far from the next best
inline constexpr uint64_t k_maze_colour_max_us = 4000000ull;
inline constexpr uint64_t k_maze_settle_us = 1500000ull;      // after the lock, before the first move (votes)
inline constexpr float k_maze_exit_out_m = 0.30f;             // past the exit cell's centre, out of the maze
// Straight runs: this far before the leg's last cell centre CTRL asks PLAN about that cell; "straight on" = the next
// cell is added to the leg (no stop). The answer takes ~20-60 ms; the follower slows only in the last few cm.
inline constexpr float k_maze_ask_ahead_m = 0.18f;  // + the arc radius before a corner (the ask must come before it)
// After a "look" answer: asked again with each new maze view (100 ms) down to this far before the centre (a straight
// answer still goes on from 1 cm; a corner needs its arc start ahead). The edge is usually seen 0.5-0.8 s after the
// first ask, the centre reached ~1.4 s after it (run 20261209_105232).
inline constexpr float k_maze_reask_min_m = 0.03f;
// Sonar pose fixes against known walls (L / R = centring, F = the front-wall reset): an echo within k_maze_fix_gate_m
// of the distance the wall's measured line gives moves the pose by k_maze_fix_gain of the difference, at most
// k_maze_fix_max_m per ping (pose_estimator clamps a step to 5 mm and would re-apply a clamped one).
inline constexpr float k_maze_fix_gain = 0.3f;
inline constexpr float k_maze_fix_max_m = 0.004f;
inline constexpr float k_maze_fix_gate_m = 0.04f;
inline constexpr float k_maze_fix_min_m = 0.03f;   // HC-SR04 is unreliable closer
inline constexpr float k_maze_fix_max_range_m = 0.45f;
inline constexpr float k_maze_fix_axis_tol_rad = 10.0f * core::k_deg_to_rad;
inline constexpr float k_maze_fix_max_turn_radps = 0.3f;
// Front-wall guard (ctrl_loop::maze_front_guard): the wall ahead of the leg's end heard over k_maze_guard_min_m
// nearer than the pose says pulls the end back by that much, at most k_maze_guard_max_m (a stop up to 6 cm off the
// centre still turns clear of the walls). Echoes over k_maze_guard_gate_m nearer are something else; only the last
// k_maze_guard_range_m (about a cell) before the wall counts.
inline constexpr float k_maze_guard_min_m = 0.015f;
inline constexpr float k_maze_guard_max_m = 0.06f;
inline constexpr float k_maze_guard_gate_m = 0.08f;
inline constexpr float k_maze_guard_range_m = 0.30f;

// Wheel travel per encoder count.
inline constexpr float k_m_per_count_l = core::k_pi * geometry::wheel_diameter_left_m / geometry::encoder_cpr_left;
inline constexpr float k_m_per_count_r = core::k_pi * geometry::wheel_diameter_right_m / geometry::encoder_cpr_right;

}  // namespace perabot::app
