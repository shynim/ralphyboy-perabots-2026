#pragma once

#include <cstddef>
#include <cstdint>

#include "geometry.h"
#include "tuning.h"

namespace perabot::perception {

// Trial 1 start (rulebook 2.2): the robot stands somewhere in the 25 cm START square, at any heading. The square
// sits in the corner of the left (x = 0) and bottom (y = 0) walls; the field's other walls are at x = width and
// y = length. Given LiDAR points in the robot's own frame (robot at the origin, heading 0, from a standing scan),
// this finds the robot's pose in the Trial 1 frame.
// The near walls start ~7-18 cm from the robot, under the LiDAR's 15 cm minimum, so only their farther parts (and
// the far walls, when they echo) are seen; black walls echo best face-on. The fit uses the arena's shape: the
// corner wedge (both near walls on the robot's negative side) fixes the heading without a 90 deg ambiguity.
struct corner_fit_params {
    float field_width_m = config::geometry::trial1_field_width_m;
    float field_length_m = config::geometry::trial1_field_length_m;
    float square_m = config::geometry::trial1_start_square_m;
    float min_centre_m = 0.03f;     // robot centre at least this far from each start wall
    float band_m = 0.015f;          // a point within this of a wall line is on that wall
    float max_range_m = 2.8f;       // points further away are ignored
    float near_range_m = 0.5f;      // near-wall evidence only this close (range scale; a row of cubes further out
                                    // looks like a wall)
    uint16_t min_near_points = 10u; // per near wall (left, bottom), or the position is not taken from the LiDAR
    uint8_t min_near_stretches = 4u; // ... and seen along at least this many consecutive 5 cm stretches (a cube
                                     // face covers 3 at most; faces that line up by chance leave gaps)
};

struct corner_fit_result {
    bool ok;            // heading_ok && near_ok: the whole pose from the LiDAR
    bool heading_ok;    // the heading is unambiguous (runner_up < 0.85)
    bool near_ok;       // both near walls seen well enough for the position
    float x_m;          // robot centre, Trial 1 frame
    float y_m;
    float angle_rad;    // robot heading, Trial 1 frame
    uint16_t n_left;    // inlier points per wall
    uint16_t n_bottom;
    uint16_t n_right;
    uint16_t n_top;
    float rms_m;        // inliers' distance from their wall line
    float runner_up;    // best score at a heading >= 10 deg away / the best score (close to 1 = ambiguous)
    uint8_t stretches_left;    // longest run of consecutive 5 cm stretches along each near wall with inliers
    uint8_t stretches_bottom;
    uint16_t points;    // points used
};

/**
 * @brief Pose of the robot in the Trial 1 frame from a standing scan (points in the robot frame, metres).
 * The far walls alone fix the heading (the right wall ~1.1 m on one side, the top ~2.3 m on the other); the position
 * needs the near walls (near_ok), which black walls may not give: then use fit_start_sonars with this heading.
 */
corner_fit_result fit_start_corner(const float* x_m, const float* y_m, size_t n, const corner_fit_params& p) noexcept;

// Ultrasonic position fix in the START square: the near walls are within every sonar's range there and sound does
// not care about colour. Ranges in sonar id order (geometry::sonar_poses); NAN = no echo.
struct sonar_fix {
    bool ok;            // >= 1 echo on each near wall agrees with the fit to 1.5 cm, and no other pose fits as well
    float x_m;
    float y_m;
    uint8_t used;       // echoes that agree
    uint8_t on_left;    // ... of them, from the left wall / the bottom wall
    uint8_t on_bottom;
    float rms_m;
    float margin_m;     // how much worse the best pose >= 1.5 cm away fits (root of the cost difference)
};

/**
 * @brief Robot centre in the START square from the sonar ranges, given the heading (Trial 1 frame). Each sonar is
 * modelled as returning the nearest point of the left / bottom wall inside its beam; the beam's width is only known
 * to lie in [half_beam_lo, half_beam_hi], so off-axis (beam edge) echoes constrain less than face-on ones.
 */
sonar_fix fit_start_sonars(float angle_rad, const float* ranges_m, const corner_fit_params& p,
                           float half_beam_lo_rad = config::tuning::sonar_half_beam_lo_rad,
                           float half_beam_hi_rad = config::tuning::sonar_half_beam_hi_rad) noexcept;

// The range a sonar would read in the START square (NAN = beyond its range): also used by the host test's sim.
float predict_start_sonar(float x_m, float y_m, float angle_rad, uint8_t sonar_id, float half_beam_rad) noexcept;

}  // namespace perabot::perception
