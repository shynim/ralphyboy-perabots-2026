#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::config::geometry {

struct sensor_pose_2d {
    float x_m;
    float y_m;
    float yaw_rad;
};

struct arm_footprint {
    float front_radius_m;
    float rear_radius_m;
    float half_width_m;
    float gripper_reach_m;
    float max_height_m;
    bool allow_turn_in_place;
};

// ---------------------------------------------------------------------------
// Chassis, wheels, encoders & arm state footprints (start values to measure)
// ---------------------------------------------------------------------------
inline constexpr float body_length_m = 0.140f;
inline constexpr float body_width_m = 0.095f;
inline constexpr float outer_wheel_width_m = 0.140f;
// Effective rolling diameters and track from the odometry calibration bench (step 4c-1, 5 Dec 2026, log
// telem_logs/20261205_093821, tools/calib_fit.py): 4-turn spins vs the IMU, 1 m straight vs a tape (966.8 mm where
// the old 45 mm said 1000.2). The tyres roll smaller than the 45 mm nominal; left and right differ by 1.5 %, which
// curved a "straight" metre by 8 deg.
inline constexpr float wheel_diameter_left_m = 0.04317f;
inline constexpr float wheel_diameter_right_m = 0.04382f;
inline constexpr float wheel_diameter_m = 0.04350f;   // mean, for code that needs one value
inline constexpr float wheel_radius_m = wheel_diameter_m * 0.5f;
// Track: wheels moved 5 Dec, now 123 mm centre to centre (tape). The 4c-1 effective value (121.2 vs 122 nominal)
// was for the old spacing: redo the odometry spin calibration (calib_fit.py) for the new effective track.
inline constexpr float wheel_track_m = 0.123f;
// BNO085 mounting: its raw yaw grows clockwise seen from above; the code's convention is CCW positive
// (pose_estimator: omega = (v_right - v_left) / track). Pass to imu_driver::set_calibration.
inline constexpr float imu_yaw_sign = -1.0f;
// From the designer's CAD (5 Dec, top / bottom / side views scaled by its 121 mm wheel spacing, +-3 mm): front
// corners (45 deg sonars, front plate) 101 mm from the axle midpoint; the gripper is at the REAR, open claw tips
// 105 mm behind the axle (closed ~92), so it sets the turn-in-place radius. Front to open gripper tip 205 mm.
inline constexpr float front_swept_radius_m = 0.101f;
inline constexpr float max_safe_turn_in_place_radius_m = 0.105f;
inline constexpr float max_chassis_dimension_m = 0.205f;

// Counts per WHEEL turn (x4 quadrature, ~50:1 N20). Measured 4 Dec 2026: 10 hand turns, L 1429.9, R 1429.7.
inline constexpr float encoder_cpr_left = 1430.0f;
inline constexpr float encoder_cpr_right = 1430.0f;
// Raw PCNT count direction when that wheel drives the robot forward (motors are mirrored).
// Measured 3 Dec 2026 on the L1 motors bench.
inline constexpr int8_t encoder_sign_left = -1;
inline constexpr int8_t encoder_sign_right = 1;

inline constexpr size_t arm_state_count = 4;
inline constexpr arm_footprint arm_footprints[arm_state_count] = {
    // ARM_STOWED
    {0.100f, 0.095f, 0.070f, 0.050f, 0.150f, true},
    // ARM_OPEN_LOW
    {0.150f, 0.095f, 0.070f, 0.130f, 0.070f, false},
    // ARM_CLOSED_LOW
    {0.150f, 0.095f, 0.070f, 0.130f, 0.070f, false},
    // ARM_CARRY
    {0.135f, 0.095f, 0.070f, 0.110f, 0.075f, true},
};

// ---------------------------------------------------------------------------
// Sensor mounting geometry (robot frame: origin at axle midpoint, +x fwd, +y left)
// ---------------------------------------------------------------------------
// LiDAR: step 6b-1 wall calibration (5 Dec, tools/lidar_calib.py, dashboard log 20261205_194436). The LDS counts
// clockwise and its 0 deg points almost backwards (yaw -169.56 deg, halves agree to 0.01 deg, tape to 0.34 deg).
// x from stances A/B 5.4 / 11.9 mm (the LiDAR read the 300 mm drive 2.3 % long; encoders trusted), y with 16.5 mm
// tyres. Pass yaw + sign to lidar_driver::set_angle_calib (the driver applies the angle; nothing else may).
// The CAD puts the LiDAR hole centre ~10 mm ahead of the axle on the centre line: agrees with the spin fit.
// x, y refit 5 Dec from the 6b-2 spin log (20261205_201058): the walls seen from all headings overlap best at
// x 7, y 0 mm (CCW and CW spins agree to 1 mm; was 9, 11: the tape side value put the 6b-3 cubes ~2 cm left).
// Range scale still open: cubes say ~2.5 % short, the 6b-1 drive said 2.3 % long (maybe a constant range offset).
inline constexpr sensor_pose_2d lidar_pose = {0.007f, 0.000f, -2.9595f};
inline constexpr float lidar_direction_sign = -1.0f;
inline constexpr float lidar_scan_plane_height_m = 0.078f;

inline constexpr size_t sonar_count = 5;
// Order: 0=front, 1=front-left 45 deg, 2=front-right 45 deg, 3=left, 4=right. From the CAD (5 Dec, +-3 mm; were
// guesses 0.070 / 0.055,0.045 / 0.000,0.060): side sonars sit 56 mm AHEAD of the axle, not on it.
// Yaw from calibration B (6 Dec, tools/sonar_trust.py, 3 corner spins): FR points ~9 deg toward the front
// (+11.8 / +8.2 / +8.5), so -36 deg, not the CAD's -45. F and L ~0; FL and R within +-5 deg (noise): kept.
inline constexpr sensor_pose_2d sonar_poses[sonar_count] = {
    {0.095f, 0.000f, 0.0f},
    {0.085f, 0.040f, 0.78539816f},
    {0.085f, -0.040f, -0.62831853f},
    {0.056f, 0.050f, 1.57079633f},
    {0.056f, -0.050f, -1.57079633f},
};

inline constexpr float qtr_axle_forward_m = 0.088f;  // measured by the user 9 Dec (CAD said 0.073: junction stops short)
inline constexpr float qtr_lateral_offset_m = 0.0f;
inline constexpr float qtr_pitch_m = 0.009525f;  // 0.375 in QTR-8RC sensor pitch
inline constexpr bool qtr_ch1_on_left = false;   // channel 1 (GPIO 4) is on the robot's RIGHT (user, 9 Dec)

// Colour sensor (LDR + WS2812 index 2) under the robot: 7 cm ahead of the axle, 2 cm right (user, 7 Dec; y is left).
inline constexpr float colour_sensor_x_m = 0.070f;
inline constexpr float colour_sensor_y_m = -0.020f;

// ---------------------------------------------------------------------------
// Arena dimensions & cell geometry
// ---------------------------------------------------------------------------
// Trial 1 frame = the arena frame of the dashboard's arena.json: origin at the outer corner of the START square
// (bottom-left of Section 1, where the left and bottom walls meet), +x across toward Section 2, +y along the field.
// Rulebook final round 2.1-2.2, Figure 1 (positions marked approx are read off the figure: measure the real arena).
inline constexpr float trial1_field_width_m = 1.22f;     // x: left wall 0 .. Section 1 / 2 wall 1.22
inline constexpr float trial1_field_length_m = 2.44f;    // y: bottom wall 0 .. top wall 2.44
inline constexpr float trial1_start_square_m = 0.25f;    // START: 25 x 25 cm in the corner (0, 0)
// Trial 1 v2: the robot is placed roughly centred in START facing +y (along the field). Pose until the wall fix.
inline constexpr float trial1_start_guess_x_m = 0.125f;
inline constexpr float trial1_start_guess_y_m = 0.125f;
inline constexpr float trial1_start_guess_angle_rad = 1.5707963f;
// The way out: a 25 cm door in the x = 1.22 wall onto the maze entry marker (approx: door y 2.095 .. 2.345, entry
// zone x 1.226 .. 1.324). The planner aims short of the wall, the robot turns to +x there and drives through.
inline constexpr float trial1_door_y0_m = 2.095f;
inline constexpr float trial1_door_y1_m = 2.345f;
inline constexpr float trial1_approach_x_m = 1.10f;      // A* goal: 12 cm before the wall, door centre
inline constexpr float trial1_goal_x_m = 1.275f;         // end: robot centre on the maze entry marker
inline constexpr float trial1_goal_y_m = 2.22f;
// Map: one 25 mm cell beyond each wall, so the fixed border cells lie just outside the field and their inner edge is
// the wall face (the planner's margin is then measured from the real wall). 50 x 99 = 4950 cells.
inline constexpr float trial1_grid_cell_m = 0.025f;
inline constexpr float trial1_grid_origin_x_m = -0.025f;
inline constexpr float trial1_grid_origin_y_m = -0.025f;
inline constexpr uint8_t trial1_grid_cols = 50u;
inline constexpr uint8_t trial1_grid_rows = 99u;
// Robot footprint for wall checks (conservative box around the CAD outline: front plate 90 mm, open gripper 105 mm
// behind the axle, wheels 70 mm either side).
inline constexpr float footprint_front_m = 0.090f;
inline constexpr float footprint_rear_m = 0.105f;
inline constexpr float footprint_half_width_m = 0.072f;
// Gripper retracted (the maze): the farthest point from the axle centre, i.e. the radius swept by a spin on the
// spot, is 94 mm (user, 7 Dec). A cell centre is 119 mm from its walls: 25 mm to spare when spinning centred.
inline constexpr float spin_radius_retracted_m = 0.094f;
// 2.5 cm cells, so only steps exist: 0.09 / 0.08 = 0.075 + corners; 0.075 = 3 cells on the axes; 0.070 (= 0.060)
// = 5 x 5 without its corners; 0.050 = 2 cells, less than the 72 mm half width (would plan into things).
inline constexpr float trial1_obstacle_inflation_m = 0.070f;
inline constexpr float trial1_cube_size_m = 0.100f;  // rulebook: fixed 10 cm cubes (perception::complete_cubes)

inline constexpr uint8_t maze_cols = 4u;
inline constexpr uint8_t maze_rows = 9u;
inline constexpr float maze_cell_pitch_m = 0.250f;
inline constexpr float maze_clear_width_m = 0.238f;
inline constexpr float maze_half_cell_m = 0.119f;
inline constexpr float maze_wall_height_m = 0.100f;
inline constexpr float maze_wall_thick_m = 0.012f;
// Maze grid in the Trial 1 frame (Figure 1; approx, the maze lock fits the real walls): cell (c, r) spans
// x0 + c * pitch .. + pitch (wall centrelines), y0 + r * pitch .. + pitch. c 0..3 along +x (away from Section 1),
// r 8 = the entry row at the Trial 1 door (y 2.095 .. 2.345), so y0 = 2.095 - 8 * 0.25. x0: the maze centred in
// Section 2 (1.22 .. 2.44) -> 1.33. Measure both on the real maze.
inline constexpr float maze_origin_x_m = 1.330f;
inline constexpr float maze_origin_y_m = 0.095f;
// Fixed as in Figure 1 (user, 7 Dec): enter the top-left cell moving +x, leave the bottom-right cell moving +x.
inline constexpr uint8_t maze_entry_col = 0u;
inline constexpr uint8_t maze_entry_row = 8u;
inline constexpr uint8_t maze_exit_col = 3u;
inline constexpr uint8_t maze_exit_row = 0u;

inline constexpr uint8_t board_cols = 3u;
inline constexpr uint8_t board_rows = 3u;
inline constexpr float board_pitch_forward_m = 0.400f;
inline constexpr float board_pitch_across_m = 0.300f;
inline constexpr float board_line_width_m = 0.020f;
inline constexpr float piece_height_m = 0.050f;

}  // namespace perabot::config::geometry