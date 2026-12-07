#pragma once

#include <cstdint>

#include "maze_model.h"

namespace perabot::planning {

// Trial 2 explorer: what to do next at a cell centre, from what is known (maze_model: edges open / wall / unknown,
// visited cells). The robot drives only through edges known open. It must:
//  - visit every dead end (tiles lie in some of them): drive in from its one neighbour and back out;
//  - know the shortest entry -> exit path;
//  - end at the exit (leaving +x).
// It plans the whole rest of the run as one tour and replans at every cell (the LiDAR keeps revealing edges):
//  - stops: every known dead end not yet read (at its neighbour, facing in), and every "look" place: a reachable cell
//    next to an unknown edge that matters (of a cell that could still be a dead end, on an optimistic shortest
//    entry -> exit path, or on the optimistic way to a needed cell not reachable yet); an edge seen from either side
//    is one stop with two possible cells;
//  - costs: k_cell_units per cell driven, k_turn_units per 90 deg turn (Dijkstra over cell x heading, so the turns
//    between stops are counted exactly), the tour ends at the exit facing +x (if the exit is not reachable yet: the
//    optimistic cell count from there);
//  - order: exact (Held-Karp DP, every order) up to k_tour_exact_max stops, else nearest-next improved by moving
//    single stops and reversing stretches until nothing gets cheaper.
// The first stop of the best tour gives the step. An unknown edge that matters on the robot's own cell is looked at
// first (it stands there already).
enum class explore_action : uint8_t {
    move,  // one cell towards the target, in `dir`
    look,  // stand here facing `dir` (a side sonar on the edge) until edge (edge_c, edge_r, edge_side) is known
    read,  // enter the dead end in `dir`, read the tile, back out (the robot is at its opening)
    done,  // nothing left that matters (complete = every question answered; false = the rest is out of reach);
           // dir = the first cell step of the cheapest known route to the exit cell (at the exit cell: leave +x)
};

struct explore_step {
    explore_action action;
    heading4 dir;
    uint8_t target_c;  // the next stop's cell (read: the dead end)
    uint8_t target_r;
    uint8_t edge_c;
    uint8_t edge_r;
    heading4 edge_side;
    bool complete;
    uint8_t stops;       // in the tour (reads + looks)
    uint8_t reads;
    uint16_t tour_units;  // the planned rest of the run, exit included (cell = k_cell_units)
    bool exact;           // the order is the optimal one
    bool exit_route;      // done: dir is a step towards the exit cell (false: at the exit cell, or no known way)
};

inline constexpr uint16_t k_cell_units = 10u;
inline constexpr uint16_t k_turn_units = 3u;   // a 90 deg turn ~ 0.3 cell: fewer cells first, then fewer turns
#ifndef EXPLORER_UNKNOWN_UNITS
#define EXPLORER_UNKNOWN_UNITS 0u
#endif
#ifndef EXPLORER_COMMIT_UNITS
#define EXPLORER_COMMIT_UNITS 8u
#endif
inline constexpr uint16_t k_unknown_units = EXPLORER_UNKNOWN_UNITS;  // planning through an unknown edge: as if open
inline constexpr uint16_t k_commit_units = EXPLORER_COMMIT_UNITS;   // keep the last next stop unless another plan saves more
inline constexpr uint16_t k_no_commit = 0xFFFFu;
inline constexpr uint8_t k_tour_exact_max = 11u;
inline constexpr uint8_t k_tour_max_stops = 48u;

// Scratch for explore_next (~50 KB: in PSRAM on the robot, allocated once). Set commit_key = k_no_commit at the start
// of a run (it remembers the stop being driven to).
struct explore_work {
    uint16_t commit_key;
    uint16_t f[1u << k_tour_exact_max][k_tour_exact_max];  // DP: best cost from stop i through set S to the exit
    uint16_t d[k_tour_max_stops + 1u][k_tour_max_stops + 1u];  // stop to stop ([n] = start / exit)
    uint8_t far_d[maze_model::k_cells][maze_model::k_cells];       // optimistic cell distances from far needed cells
};

// Could cell (c, r) still be a dead end? At most one known opening, not decided (3 walls + 1 opening is decided), not
// the entry or exit cell (their doors are openings).
bool maybe_dead_end(const maze_model& m, uint8_t c, uint8_t r) noexcept;

// Not reentrant (a static Dijkstra heap): one caller task (PLAN on the robot).
explore_step explore_next(const maze_model& m, uint8_t c, uint8_t r, heading4 h, explore_work& w) noexcept;

// The first cell step of the cheapest known-open route from (c, r) facing h to (tc, tr) (cells + turns, any arrival
// heading). False: no route, or already there. Not reentrant (see explore_next).
bool route_step(const maze_model& m, uint8_t c, uint8_t r, heading4 h, uint8_t tc, uint8_t tr, heading4& dir) noexcept;

}  // namespace perabot::planning
