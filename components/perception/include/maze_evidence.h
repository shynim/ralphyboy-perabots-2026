#pragma once

#include <cmath>
#include <cstdint>

#include "geometry.h"

namespace perabot::perception {

// The maze's wall centrelines as found at the start (wall_fit.h), in the map frame: vertical line k at
// x0 + k * pitch (k 0..cols), horizontal line k at y0 + k * pitch (k 0..rows). Cell (c, r) lies between lines c, c+1
// and r, r+1. maze_evidence then refits the grid to the walls it measures.
struct maze_grid {
    float x0_m;
    float y0_m;
    float pitch_m;
};

// Same values as planning::edge_state (perception sits below planning).
enum class edge_vote : uint8_t { unknown = 0, open = 1, wall = 2 };

// Wall / open votes for every edge of the maze from LiDAR beams and side sonar pings (Trial 2).
// Geometry (home maze 7 Dec: pitch ~26.0 x 25.8 cm, not 25; segments of one line up to 5 cm apart):
//  - every wall segment (edge) measures its own centreline from the hits on it (each face +- half the thickness);
//  - the cell grid is one regular grid per direction (origin + pitch), fitted to the measured segments (weighted,
//    then again without those > 3 cm off). The pitch is fitted only once the segments span 3 lines (one corridor's
//    two walls gave 266 mm on the robot), within 8 % of the configured one; until then the lock's pitch is used.
// Votes:
//  - LiDAR hit within config::tuning::maze_lidar_max_m on the middle of an edge, within 6 cm of its grid line (or
//    3 cm of the segment's own position once it has one): +1 wall. Hits 3-6 cm off the line must be nearer the
//    edge's middle (a perpendicular wall a few cm off its own line must not pass as this edge).
//  - LiDAR beam passing through the whole band where the edge's wall could be (its own position +-3 cm, else the
//    line +-6 cm), on the edge's middle, before its hit and within maze_lidar_open_max_m: +1 open. A wall a few cm
//    off its line can never be called open. A beam without a return says nothing (it may go over a wall).
//  - Side sonar (L / R, robot near an axis): echo at the edge's face = wall; echo well beyond it, or none = open.
//  - Front sonar (F, robot near an axis, 9 Dec): an echo is the nearest face within +-42 deg, so every edge in the
//    robot's own row/column ahead of it with its face well before the echo is open. Open votes only: an echo at an
//    edge's face may come from a wall in the next row on the same line (or a wall end), and no echo can be a miss.
// Only trusted states (user, 7 Dec): a wall needs k_wall_votes, at least one of them close (far hits smear at
// corner posts: 1 deg = 1.3 cm at 0.75 m, a false wall on the robot 7 Dec), and open votes <= 1/4 of them; open needs
// k_open_votes and wall votes <= 1/8; otherwise unknown. Close votes (<= 40 cm, and sonar) count 3x and wear the
// opposite count down.
class maze_evidence {
public:
    static constexpr uint8_t k_cols = config::geometry::maze_cols;
    static constexpr uint8_t k_rows = config::geometry::maze_rows;
    static constexpr uint16_t k_wall_votes = 6u;   // e.g. two close hits, or six far ones
    static constexpr uint16_t k_open_votes = 9u;

    void reset(const maze_grid& g) noexcept;
    const maze_grid& grid() const noexcept { return grid_; }  // the start fit

    // The cell grid's lines: vertical k 0..cols (x), horizontal k 0..rows (y).
    float line_x(uint8_t k) const noexcept { return fx_.origin_m + static_cast<float>(k) * fx_.pitch_m; }
    float line_y(uint8_t k) const noexcept { return fy_.origin_m + static_cast<float>(k) * fy_.pitch_m; }
    // The fitted pitches; false while neither direction's segments span 3 lines.
    bool measured_pitch(float& x_m, float& y_m) const noexcept;
    // The cell's centre between its real walls (each its own segment position): both sides walls = midway, one =
    // half a cell from it, none = the grid.
    bool cell_centre(uint8_t c, uint8_t r, float& x, float& y) const noexcept;
    // An edge's wall centreline (x for side 0 / 2, y for 1 / 3): its own measured position if it has enough hits,
    // else its grid line. measured = it has its own.
    float edge_pos(uint8_t c, uint8_t r, uint8_t side, bool* measured = nullptr) const noexcept;
    // Hits on all segments of a line.
    uint32_t line_hits_x(uint8_t k) const noexcept;
    uint32_t line_hits_y(uint8_t k) const noexcept;

    // One LiDAR beam from the LiDAR centre (lx, ly) along the map-frame angle a_rad; r_m = its return (valid only).
    void add_beam(float lx, float ly, float a_rad, float r_m, bool valid) noexcept;

    // One side sonar ping: sensor at (sx, sy) looking along axis_rad (within ~10 deg of a grid axis: the caller
    // checks), echo range already corrected (maze_sonar_bias_m), or no echo (echo = false). Pings off the middle
    // of an edge (near a post) are ignored.
    void add_side_ping(float sx, float sy, float axis_rad, float range_m, bool echo) noexcept;
    // One front sonar echo (range corrected as above): open votes for the edges ahead whose face is well before it,
    // up to the first one the axis meets off its middle.
    void add_front_ping(float sx, float sy, float axis_rad, float range_m) noexcept;

    // Edges by cell and side: side 0 east, 1 north, 2 west, 3 south (planning::heading4 order).
    edge_vote state(uint8_t c, uint8_t r, uint8_t side) const noexcept;
    void votes(uint8_t c, uint8_t r, uint8_t side, uint16_t& wall, uint16_t& open) const noexcept;

    // Which cell a map point is in (false: outside the maze).
    bool cell_of(float x, float y, uint8_t& c, uint8_t& r) const noexcept;

private:
    struct counts {
        uint16_t wall;
        uint16_t open;
        float pos_sum;  // hits on this segment as centreline positions
        uint16_t pos_n;
        bool near_wall;  // a close hit (<= 40 cm) or a side sonar echo said wall: far hits alone never make a wall
    };
    struct grid_fit {
        float origin_m;
        float pitch_m;
        bool pitch_measured;
    };
    static constexpr uint16_t k_edge_min_hits = 5u;
    static constexpr uint16_t k_edge_max_hits = 2000u;
    static float seg_pos(const counts& e, float line) noexcept {
        return (e.pos_n >= k_edge_min_hits) ? e.pos_sum / static_cast<float>(e.pos_n) : line;
    }
    // A measured wall segment whose face (its centreline +- half the thickness, + 3 cm: hits on a wall end near the
    // LiDAR blind zone land ~3 cm off it) the coordinate v lies on.
    static bool on_wall_face(const counts& e, float line, float v) noexcept {
        return e.pos_n >= k_edge_min_hits && e.wall > e.open &&
               std::fabs(v - seg_pos(e, line)) <= 0.5f * config::geometry::maze_wall_thick_m + 0.03f;
    }
    // The grid of one direction from its measured segments (vertical = v_, else h_).
    grid_fit fit_grid(bool vertical) const noexcept;
    void refit() noexcept;
    // Index of the interval of lines that v lies in, and how far along it (0..1); false outside.
    bool locate_x(float v, int& idx, float& f) const noexcept;
    bool locate_y(float v, int& idx, float& f) const noexcept;

    counts* edge_ptr(uint8_t c, uint8_t r, uint8_t side) noexcept;
    const counts* edge_ptr(uint8_t c, uint8_t r, uint8_t side) const noexcept;
    // A close vote (`near`) also wears the opposite count down by 1/8: the latest close look wins over old far ones.
    static void vote(counts& e, bool wall, uint16_t w, bool near) noexcept;
    // A LiDAR hit at (hx, hy) seen from (lx, ly): the edge it is on, if any (wall vote + segment position).
    void take_hit(float lx, float ly, float hx, float hy, float r_m) noexcept;
    // Open votes for the edges of one direction that the beam passes through.
    void take_misses(float lx, float ly, float ca, float sa, float reach, bool vertical) noexcept;

    maze_grid grid_{};
    grid_fit fx_{};
    grid_fit fy_{};
    uint16_t hits_since_fit_ = 0u;
    counts v_[k_rows][k_cols + 1u]{};  // vertical edges: [row][line]
    counts h_[k_rows + 1u][k_cols]{};  // horizontal edges: [line][col]
};

}  // namespace perabot::perception
