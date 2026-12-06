// Trial 1 v2 start fix: the left (x = 0) and bottom (y = 0) walls from LiDAR points gathered while the robot spins
// once near the START corner. The walls are black: only the face-on stretch of each wall echoes (calibration A), so
// each wall gives a short straight segment; the two segments fix x, y and the heading.
#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::perception {

struct wall_fix_params {
    float max_heading_err_rad = 0.35f;  // the guess heading is this good (initial headings are tried across it)
    float max_shift_m = 0.12f;          // ... and the guess position this good
    float band_m[3] = {0.10f, 0.03f, 0.015f};  // inlier band around each wall line, per iteration
    float corner_skip_m = 0.06f;        // points this close to both walls are not used (corner)
    float max_along_m = 0.9f;           // a wall point at most this far along its wall
    uint16_t min_points = 15u;          // per wall
    float max_rms_m = 0.012f;
};

struct wall_fix_result {
    bool ok;
    float rot_rad;      // correction: p_true = R(rot) * (p_guess - centre) + centre + (dx, dy)
    float dx_m;
    float dy_m;
    uint16_t n_left;
    uint16_t n_bottom;
    float rms_left_m;
    float rms_bottom_m;
    float span_left_m;  // length of wall seen
    float span_bottom_m;
};

// Points in the guess frame (the robot's dead-reckoned frame); centre = the robot's guessed position during the spin.
wall_fix_result fit_start_walls(const float* x_m, const float* y_m, size_t n, float centre_x_m, float centre_y_m,
                                const wall_fix_params& p) noexcept;

// Applies a fix to a pose in the guess frame.
void apply_wall_fix(const wall_fix_result& f, float centre_x_m, float centre_y_m, float& x_m, float& y_m,
                    float& angle_rad) noexcept;

}  // namespace perabot::perception
