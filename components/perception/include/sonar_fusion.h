#pragma once

#include <cstdint>

#include "geometry.h"
#include "occupancy_grid.h"
#include "tuning.h"

namespace perabot::perception {

// Ultrasonic spike filter (8a+). One HC-SR04 echo is never trusted: a ping can hear the previous ping's echo, a
// cross-talk echo or the floor. An echo is confirmed once `confirm_count` echoes in a row agree: each range must
// match the previous one minus how far the sensor moved along its beam (driving at a wall shortens the range), and
// the beam must not have swung more than `max_swing_rad` between them (a turn looks at something else).
// A missing echo or a disagreeing one restarts the count.
struct sonar_filter_params {
    float agree_m = config::tuning::sonar_agree_m;
    uint8_t confirm_count = config::tuning::sonar_confirm_count;
    float max_swing_rad = 0.12f;  // ~7 deg
};

struct sonar_reading {
    bool confirmed;   // this echo agrees with the last confirm_count - 1
    float range_m;    // NAN = no echo
    uint8_t streak;   // agreeing echoes so far
};

class sonar_filter {
public:
    void set_params(const sonar_filter_params& p) noexcept { p_ = p; }
    void reset() noexcept;
    // One ping of one sensor: its range (NAN = no echo) and the sensor's position and beam axis (map frame) at the
    // ping. Sensor ids >= sonar_count are ignored (returns not confirmed).
    sonar_reading update(uint8_t id, float range_m, float sx_m, float sy_m, float axis_rad) noexcept;

private:
    struct last_echo {
        float range_m;
        float sx_m;
        float sy_m;
        float axis_rad;
        uint8_t streak;
    };
    sonar_filter_params p_{};
    last_echo last_[config::geometry::sonar_count]{};
};

// What fuse_sonar_echo did with an echo.
enum class sonar_fuse_result : uint8_t {
    reinforced = 0,  // added to a cell on the beam's arc that was already occupied (LiDAR or earlier echoes)
    beside = 1,      // put next to an occupied cell on the arc (the same object, seen from another side)
    placed = 2,      // put on the arc cell nearest the beam axis that the LiDAR has not seen as free
    wall = 3,        // a field wall lies on the arc at this range: it explains the echo, nothing added
    lidar_free = 4,  // the LiDAR saw every arc cell as free: an off-axis or false echo, nothing added
    outside = 5,     // the arc is off the map, or bad input
};

/**
 * @brief Adds one confirmed ultrasonic echo to the grid (fusion with the LiDAR's evidence).
 * The echo says "the nearest surface inside the beam is range_m away", i.e. somewhere on an arc of +-half_beam
 * around the axis, not on the axis. The LiDAR's map says where it is not (cells it has seen through), and where
 * objects already are. So: a wall on the arc explains the echo (no evidence: walls are fixed cells already, and a
 * point just in front of a wall would narrow the field); else an occupied arc cell gets the weight (the same
 * object); else a cell beside an occupied one; else the arc cell nearest the axis that is not LiDAR-free. If the
 * whole arc is LiDAR-free the echo is dropped. `near`: a close confirmed echo, marked so it counts like the LiDAR
 * for cube completion (occupancy_grid::add_point_hit).
 */
sonar_fuse_result fuse_sonar_echo(occupancy_grid& grid, float sx_m, float sy_m, float axis_rad, float range_m,
                                  float half_beam_rad, int16_t weight, bool near = false,
                                  int16_t lidar_free_evidence = config::tuning::sonar_lidar_free_evidence) noexcept;

}  // namespace perabot::perception
