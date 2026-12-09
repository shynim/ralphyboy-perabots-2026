// PLAN task internals, shared by plan_map.cpp (state + map work), plan_localise.cpp and plan_task.cpp. PLAN only:
// no other task touches anything declared here.
#pragma once

#include "app.h"

namespace perabot::app {

// The tracker turns on the spot first when its path leaves more than this off the nose (path_follower.cpp).
inline constexpr float k_in_place_enter_rad = 0.7854f;
inline constexpr float k_robot_free_radius_m = 0.09f;  // cube completion never grows a cube onto the robot
// Margins by relax level: obstacle inflation (half width 72 mm; 2.5 cm cells) and the clearance a turn on the spot needs.
inline constexpr float k_inflation_m[3] = {geometry::trial1_obstacle_inflation_m, 0.070f, 0.070f};  // the floor: only turn room relaxes
inline constexpr float k_turn_need_m[3] = {geometry::max_safe_turn_in_place_radius_m, 0.095f, 0.090f};

// ---- state (plan_map.cpp)
extern core::map_snapshot* s_comp_p;     // the snapshot with completed cubes (PSRAM)
extern core::map_snapshot* s_inf_p;      // inflated (PSRAM)
extern core::map_snapshot* s_cubes_p;    // completed, without the wall band (PSRAM)
extern uint8_t* s_clear_p;               // each cell's distance to the margin (planning::compute_clearance)
extern uint8_t* s_show_p;                // the map as the dashboard shows it (PSRAM)
extern plan_msg* s_plan_p;               // the path it last sent (PSRAM)
extern planning::astar_result s_astar;
extern float s_in_x[tuning::max_path_points + 2u];  // robot + A* cells + approach point
extern float s_in_y[tuning::max_path_points + 2u];
extern core::pose s_start_fix;           // for the marks
extern bool s_have_fix;
extern perception::cube_box s_trusted[k_max_trusted];  // completed cubes, kept for the whole run
extern size_t s_n_trusted;
extern float s_nogo_x[k_max_nogo];       // where the robot got stuck (oldest first)
extern float s_nogo_y[k_max_nogo];
extern size_t s_n_nogo;
extern float s_tblock_x[k_max_turn_blocks];  // corners too tight to turn at, this make_plan call only
extern float s_tblock_y[k_max_turn_blocks];
extern size_t s_n_tblock;
extern uint8_t s_relax;                  // margin level being tried (0..2), make_plan tries all
extern uint8_t s_plan_relax;             // the level the current plan was made with
extern float s_esc_x[k_escape_points];   // obstacle points for plan_escape
extern float s_esc_y[k_escape_points];

// ---- Trial 2 explorer (plan_maze.cpp)
bool plan_maze_alloc();               // its scratch in PSRAM (once, at boot)
void plan_maze_step(uint64_t now_us);  // answers CTRL's explorer question, if a new one is waiting

// ---- map work (plan_map.cpp)
// The plan as points (type 14, tag 255), in path order.
void send_plan(uint64_t now_us, const plan_msg& p);
// Trial 1 marks (type 14, tag 254): the start fix and its heading, the approach point, the goal.
void send_marks(uint64_t now_us);
// The map as the robot plans on it (type 47). s_comp_p must hold the completion of `snap`.
void send_map(uint64_t now_us, const core::map_snapshot& snap);
// Completes the snapshot's cubes (straight face seen only) into s_comp_p / s_cubes_p; kept boxes never go away.
void complete(const core::map_snapshot& snap, const core::pose& robot);
// Room for a turn on the spot at (x, y): mapped cubes (after complete) and the field's walls.
float turn_clearance_m(float x, float y);
// The no-go marks and the turn blocks into the completed map (as cell_unconfirmed).
void stamp_nogo(core::map_snapshot& m);
void drop_oldest_nogo();
// A way to a spot where a full turn is clear (completed map + fresh agreeing sonar echoes).
planning::escape_plan find_escape(const core::map_snapshot& snap, const core::pose& pose, float max_back_m);

// ---- plan_localise.cpp
// The START wall fix after the start spin; answers CTRL through s_loc_mbox.
void localise(uint64_t now_us, uint32_t seq);

}  // namespace perabot::app
