// CTRL (core 1, 5 ms): the robot's one control loop, as a class so each stage reads on its own.
//   ctrl_task.cpp   the loop: sense -> abort -> sequence -> plans -> primitive -> sonar watch -> wheels + motors ->
//                   next step -> telemetry (this order is the behaviour: keep it)
//   ctrl_trial1.cpp the Trial 1 sequence: task select (button 2), the run's phases, plans from PLAN, recovery,
//                   what to do when a move finishes
#pragma once

#include "app.h"

namespace perabot::app {

// CTRL's control objects (ctrl_task.cpp); CTRL only.
extern perabot::control::wheel_pi s_pi_left;
extern perabot::control::wheel_pi s_pi_right;
extern perabot::control::primitives s_prim;
extern perabot::estimation::pose_estimator s_est;

// The drive calibration CTRL uses now (drive_cal.h; applied while idle, ctrl_task.cpp). CTRL only.
extern drive_cal s_drive_now;
inline float m_per_count_l() noexcept {
    return core::k_pi * s_drive_now.wheel_d_left_m / geometry::encoder_cpr_left;
}
inline float m_per_count_r() noexcept {
    return core::k_pi * s_drive_now.wheel_d_right_m / geometry::encoder_cpr_right;
}

// CTRL's own track (trial frame), a point every k_trail_step_m: the way back is known free (ctrl_trial1.cpp).
void trail_clear();
void trail_add(const core::pose& p);
// How far the robot can back up in a straight line along its own track (the rear has no sensor).
float trail_back_m(const core::pose& p);

// Task 2's motion limits (faster turns, corner arcs) on / Trial 1's (ctrl_task.cpp).
void use_maze_limits(bool on) noexcept;
void use_board_limits(bool on) noexcept;  // Task 3's turn limits (ctrl_task.cpp)

// Arm positions (arm_positions.us[] index; calibration 3 sets them, ctrl_trial3 uses them).
enum : uint8_t { k_grip_retracted = 0, k_grip_gripped, k_lift_down, k_lift_neutral, k_lift_up };

class ctrl_loop {
public:
    void init() noexcept;
    void tick(uint64_t now_us, uint64_t period_us) noexcept;

private:
    // Values of the current tick (reset at its start).
    struct tick_state {
        uint64_t now_us = 0ull;
        uint32_t now_ms = 0u;
        uint64_t period_us = 0ull;
        float dt_s = 0.0f;
        uint64_t in_phase_us = 0ull;  // at the tick's start (a phase entered this tick does not reset it)
        core::wheel_sample ws{};
        core::pose pose{};
        perabot::control::primitive_output po{};
        bool step_done = false;       // a step finished without a primitive (start the next one now)
        bool moving_phase = false;
        bool running = false;         // the primitive is running and drives the wheels this tick
        float tgt_l = 0.0f;
        float tgt_r = 0.0f;
        drivers::motor_step_output out{};
    };

    // ---- loop stages (ctrl_task.cpp)
    void sense() noexcept;
    void check_abort() noexcept;
    void step_primitive() noexcept;
    void sonar_watch() noexcept;
    void drive_wheels() noexcept;
    void publish() noexcept;

    // ---- Trial 1 (ctrl_trial1.cpp)
    void sequence() noexcept;
    void task_select(bool tapped1, bool tapped2, bool held1, bool held, bool spinning_up) noexcept;
    void start_run() noexcept;
    void run_phases() noexcept;
    void take_plans() noexcept;
    void next_step() noexcept;

    // ---- drive calibration from the dashboard (ctrl_drive.cpp): new values while idle, motor ID / odometry benches
    bool drive_tick() noexcept;  // true = a bench owns this tick (the rest of the loop is skipped)
    void drive_cal_apply(const drive_cal& c) noexcept;  // ctrl_task.cpp
    void drive_bench_start(uint8_t kind) noexcept;
    void drive_bench_end(const char* why) noexcept;
    void drive_motor_id() noexcept;
    void drive_odometry() noexcept;

    // ---- calibration 1: colour sensor (ctrl_calib.cpp)
    void calib_start() noexcept;
    void calib_step(bool tapped1, bool tapped2, bool held, bool held1) noexcept;
    void calib_mode(uint8_t mode) noexcept;
    void calib_colour(bool tapped1) noexcept;
    void calib_line(bool tapped1) noexcept;
    void line_sweep_end() noexcept;

    // ---- task 2, Trial 2 (ctrl_trial2.cpp)
    void maze_start() noexcept;
    void maze_step(bool tapped1, bool tapped2, bool held) noexcept;
    void maze_end(const char* why) noexcept;
    // The colour read of the dead end (c, r) under the sensor: call until true (decided, or gave up: unknown); the
    // tile goes into km_ and s_maze_blue/green_cells. maze_col_on_ = false restarts it.
    bool maze_colour_step(uint8_t c, uint8_t r) noexcept;
    void maze_take_lock() noexcept;
    void maze_decide() noexcept;              // at a cell centre: the explorer's next step (move / look / read / done)
    void maze_sync_model() noexcept;          // km_ edges from PERCEPT's view + the edges given up on
    void maze_go_dir(uint8_t h) noexcept;     // one cell in direction h: turn first if needed, then drive
    void maze_turn_to(uint8_t h) noexcept;    // turn on the spot only (a look)
    void maze_finish() noexcept;              // explored: the clues, NVS, then the route out
    void maze_drive_to(int c, int r) noexcept;
    void maze_run_ahead() noexcept;           // driving: pass cell centres, ask ahead, lengthen a straight run
    void maze_arrive(int c, int r, uint8_t h) noexcept;  // a cell centre reached (stopping there or passing through)
    void maze_move_done(bool ok) noexcept;    // from next_step
    void maze_sonar_fixes() noexcept;         // driving: pose corrections from the L / R / F sonars and known walls
    bool maze_sonar_fix(uint8_t id, float range_m, int max_cells, float& res_m) noexcept;
    void maze_front_guard() noexcept;          // driving: a front echo nearer than the leg's end wall pulls the end back

    // ---- task 3, Trial 3 (ctrl_trial3.cpp): step 1 = the line bench
    void board_start() noexcept;
    void board_step(bool tapped2, bool held) noexcept;
    void board_end(const char* why) noexcept;
    void board_move_done(bool ok) noexcept;   // from next_step
    // A follow from here (line under the row). kind: 'j' to junctions, 'a' approach to a piece, 'd' a distance
    // (junctions ignored), 'e' to the END square.
    void board_follow(char kind) noexcept;
    void board_run_op() noexcept;             // start the program's current op
    bool board_op_needs_line() const noexcept;
    void place_start() noexcept;
    void board_read_line() noexcept;          // a new QTR read: steer + events
    void board_junction(const perception::line_event& ev) noexcept;
    bool board_phase() const noexcept;        // one of Task 3's phases
    void pick_start(float edge_ahead_m) noexcept;  // stopped before the square: back off, turn, reverse in, grip
    void pick_next() noexcept;                // the pickup's next step (a move / arm step done)
    void pick_arm_step() noexcept;            // pick_arm phase: wait for the servos, then dwell

    // ---- arm calibration (ctrl_servo.cpp): calibration 3
    void arm_start() noexcept;
    void arm_step(bool tapped1, bool tapped2, bool held1) noexcept;
    void arm_mode(uint8_t mode) noexcept;
    void arm_prompt() noexcept;
    void arm_move(uint8_t pose) noexcept;
    void arm_snap(uint8_t pose) noexcept;   // straight there, no glide (Task 3: let go of a placed piece)
    void servo_release() noexcept;          // both servos soft (no pulses)
    void servo_soft(bool lift) noexcept;    // one servo soft
    void arm_servo_tick() noexcept;         // every tick: glide to the targets; soft unless the arm calibration drives
    bool arm_at_target() const noexcept;

    // ---- actions (ctrl_trial1.cpp)
    void enter(bench_phase next, uint64_t now_us) noexcept;
    void motors_on(bool on) noexcept;
    void halt(uint64_t now_us, const char* why) noexcept;
    void fresh_wheels() noexcept;
    // Plan from where the robot is (after `delay_us`).
    void ask_plan(uint64_t now_us, uint64_t delay_us) noexcept;
    // Never just stop: stand still, then PLAN finds a way to a spot where a full turn is clear. `nogo`: mark the
    // spot ahead so the next plan goes another way.
    void recover(uint64_t now_us, const core::pose& p, const char* why, bool nogo) noexcept;
    void look_spin(uint64_t now_us, const core::pose& p, const char* what) noexcept;
    // The recovery guards trip only on getting closer than the ranges noted here.
    void note_sonar_start(uint64_t now_us) noexcept;
    // Drive the path in s_path_x/y; if it leaves well off the nose, face it first (aim) and let the sonars look.
    void go_path(uint64_t now_us, const core::pose& p) noexcept;
    // At a spot where turning is clear after a recovery: replan, scan or look around (by plan_fails_).
    void after_escape(uint64_t now_us, const core::pose& p) noexcept;
    // Trial 1 v2 start: the arc out of START, then the spin whose LiDAR points PLAN's wall fix uses.
    void start_exit(uint64_t now_us) noexcept;
    void start_fix_spin(uint64_t now_us, const char* what) noexcept;
    // A confirmed echo right ahead while driving: stop, turn +-k_probe_half_rad (sonar_placer maps it), replan.
    void start_probe(uint64_t now_us, const core::pose& p, uint8_t sonar, float range_m, const char* why) noexcept;
    // A no-go mark where sonar `sonar` heard an echo range_m away (on its axis): PLAN keeps the path off it.
    void nogo_at_echo(const core::pose& p, uint8_t sonar, float range_m) noexcept;
    // Scan: turn to centre - half, sweep to centre + half, then plan.
    void start_scan(uint64_t now_us, const core::pose& p, float centre_rad, float half_rad) noexcept;
    size_t take_path(const plan_msg& pm) noexcept;
    void start_drive(uint64_t now_us) noexcept;

    tick_state t_{};
    loop_window win_{};
    uint32_t tick_ = 0u;
    core::imu_sample imu_{};
    float prev_yaw_rad_ = 0.0f;
    uint32_t pose_seq_ = 0u;

    // Select while idle: button 2 taps = task, hold = start it; button 1 taps = calibration, hold = enter it.
    uint8_t task_sel_ = 0u;            // 0 none (power-on), 1..3 picked by button 2 taps
    uint32_t drive_cal_crc_ = 0u;       // the drive_cal applied (0 = header defaults from init)
    uint32_t drive_req_seen_ = 0u;
    uint32_t drive_next_seen_ = 0u;
    uint32_t drive_abort_seen_ = 0u;
    uint8_t calib_sel_ = 0u;           // 0 none, 1 = colour, 2 = line
    uint32_t taps_seen_ = 0u;
    uint32_t holds_seen_ = 0u;
    uint32_t holds1_seen_ = 0u;
    uint64_t spinup_since_us_ = 0ull;  // task 1 confirmed, waiting for the LiDAR rpm

    // Colour calibration: mode 1 = trace, 2 = calibration, 3 = test.
    uint8_t calib_mode_ = 1u;
    // Colour calibration: the surface being taken (tile_ref order), its reads so far, the signatures.
    static constexpr uint8_t k_calib_col_reads = 3u;
    uint8_t calib_col_ref_ = 0u;
    uint8_t calib_col_n_ = 0u;       // reads in so far (while calib_col_busy_)
    bool calib_col_busy_ = false;
    uint32_t calib_col_seq_ = 0u;
    float calib_col_sum_[4]{};       // off, r, g, b
    perception::colour_refs calib_refs_{};
    // Line calibration (calibration 2): one sweep, min / max raw us per channel.
    uint32_t line_seq_ = 0u;
    uint64_t line_sweep_us_ = 0ull;  // sweep start
    uint32_t line_sweep_n_ = 0u;     // reads taken
    perception::line_calib line_cal_{};
    uint32_t maze_lock_seen_ = 0u;  // the last maze lock CTRL took from PERCEPT

    // Task 2 cell moves (ctrl_trial2.cpp). Cell (-1, entry row) = the entry marker, outside the maze.
    maze_view mv_{};                  // CTRL's copy of PERCEPT's newest view
    uint32_t maze_view_floor_ = 0u;   // views up to this seq are from before the last lock
    bool maze_go_ = false;            // button 2 tap: moving (else standing)
    uint64_t maze_locked_us_ = 0ull;  // when the lock was applied (0 = not yet)
    uint64_t maze_t0_us_ = 0ull;      // go pressed
    int8_t maze_c_ = -1;
    int8_t maze_r_ = 0;
    uint8_t maze_h_ = 0u;             // heading4: 0 E, 1 N, 2 W, 3 S
    int8_t maze_nc_ = 0;              // the cell being driven to
    int8_t maze_nr_ = 0;
    uint8_t maze_nh_ = 0u;
    bool maze_leaving_ = false;       // driving out through the exit
    uint16_t maze_cells_ = 0u;        // cells driven
    planning::maze_model km_{};       // the explorer's maze: PERCEPT's edges, visited cells, edges given up on
    uint8_t maze_forced_[(maze_view::k_edges + 7) / 8]{};  // edges taken as walls after a look (maze_view::index)
    int16_t maze_look_idx_ = -1;      // the edge being looked at (maze_view::index), -1 none
    uint8_t maze_look_c_ = 0u;        // ... as cell + side
    uint8_t maze_look_r_ = 0u;
    uint8_t maze_look_side_ = 0u;
    bool maze_asked_ = false;         // an explorer question to PLAN is open (s_maze_asks)
    bool maze_ask_new_run_ = true;    // the next question starts a run (PLAN forgets its commitment)
    bool maze_ask_late_ = false;
    uint32_t maze_ask_seq_ = 0u;
    uint64_t maze_ask_us_ = 0ull;
    uint64_t maze_look_us_ = 0ull;    // facing it since
    bool maze_turn_only_ = false;     // the maze_turn is a look (no drive after it)
    bool maze_finishing_ = false;     // explored: driving the route out
    int8_t maze_read_c_ = 0;          // the dead end being read
    int8_t maze_read_r_ = 0;
    float maze_read_in_m_ = 0.0f;     // how far it drove in (back out the same)
    uint64_t maze_dwell_us_ = 0ull;   // in the dead end since (0 = not dwelling)
    bool maze_col_on_ = false;        // a dead end's colour reads are running
    bool maze_col_pending_ = false;   // drove into a dead end (read): its colour is still to be read
    uint64_t maze_col_t0_us_ = 0ull;
    uint32_t maze_col_seq_ = 0u;      // the last colour sample seen
    uint8_t maze_col_n_ = 0u;         // reads taken
    core::colour_class maze_col_last_ = core::colour_class::colour_unknown;
    float maze_col_best_margin_ = 0.0f;
    core::colour_class maze_col_best_ = core::colour_class::colour_unknown;
    uint16_t maze_looks_ = 0u;
    uint16_t maze_reads_ = 0u;
    uint32_t maze_ping_ms_[k_sonars]{};
    int16_t maze_lat_mm_ = 0;         // this leg: last side-sonar residual, front residual, corrections
    int16_t maze_fwd_mm_ = 0;
    uint16_t maze_fixes_ = 0u;
    // The leg being driven: point 0 = where it started, then cell centres (a straight run through several cells: the
    // next cell is added while driving if PLAN says go on straight there), the last may be the point out of the exit.
    static constexpr uint8_t k_maze_run_max = 32u;
    static constexpr uint8_t k_arc_points = 6u;   // a corner arc: 15 deg steps
    static constexpr int8_t k_run_out = -1;       // maze_run_c_: the point out of the exit
    static constexpr int8_t k_run_arc = -2;       // maze_run_c_: an arc point (not a cell)
    float maze_px_[k_maze_run_max]{};
    float maze_py_[k_maze_run_max]{};
    int8_t maze_run_c_[k_maze_run_max]{};  // the cell of each point (or k_run_out / k_run_arc)
    int8_t maze_run_r_[k_maze_run_max]{};
    uint8_t maze_run_h_[k_maze_run_max]{};  // heading4 the robot passes the point with
    uint8_t maze_run_n_ = 0u;               // points in the leg
    uint8_t maze_run_next_ = 1u;            // the first point not passed yet
    bool maze_pre_asked_ = false;           // PLAN asked about the leg's last cell (go on straight?)
    uint32_t maze_pre_seq_ = 0u;
    bool maze_pre_look_ = false;            // it said look: ask again with each new maze view (seen on the way?)
    uint32_t maze_pre_view_ = 0u;           // the maze view seq the last ask was made with
    // Front-wall guard: the leg end it watches (cell, heading), its planned position, the last F ping, the shift logged.
    int8_t maze_guard_c_ = -1;
    int8_t maze_guard_r_ = 0;
    uint8_t maze_guard_h_ = 0u;
    float maze_guard_x_ = 0.0f;
    float maze_guard_y_ = 0.0f;
    uint32_t maze_guard_ms_ = 0u;
    int16_t maze_guard_mm_ = 0;
    // A pose correction for the next tick's estimator step (<= 4 mm: the estimator re-applies a clamped one).
    core::pose_correction corr_{};
    bool corr_pending_ = false;
    // Button 1 taps seen; arm calibration state.
    uint32_t btn1_taps_seen_ = 0u;
    uint8_t arm_mode_ = 0u;        // 0 choosing, 1 set positions, 2 test
    uint8_t arm_pick_ = 1u;        // mode 0: the one tap 1 starts
    uint8_t arm_pose_ = 0u;        // mode 1: the position being set; mode 2: the last one moved to
    uint8_t arm_seq_ = 0u;         // mode 2: test sequence step (0 = not running)
    uint64_t arm_seq_us_ = 0ull;   // sequence: the last tick a servo was still moving
    arm_positions arm_{};          // working copy (mode 1 edits it)
    bool servo_on_[2]{};           // pulses going out: [0] grip, [1] lift
    uint16_t servo_tgt_us_[2]{};   // where each servo is going
    float servo_cur_us_[2]{};      // the pulse being sent (0 = never driven: the first command goes straight there)

    // The run.
    bench_phase ph_ = bench_phase::waiting;
    uint32_t run_ = 0u;
    uint64_t phase_start_us_ = 0ull;
    uint64_t run_start_us_ = 0ull;
    bool localised_ = false;
    bool by_sonar_ = false;
    uint8_t door_leg_ = 0u;        // 0 turning to +x, 1 driving through
    bool plan_asked_ = false;
    uint64_t plan_ask_after_us_ = 0ull;
    float max_cross_m_ = 0.0f;
    float turned_rad_ = 0.0f;      // summed tick by tick during the spin
    uint32_t last_plan_seq_ = 0u;
    uint32_t replans_ = 0u;
    uint32_t recoveries_ = 0u;
    uint8_t loc_tries_ = 0u;
    uint8_t plan_fails_ = 0u;      // plans failed in a row (no path / none in time): 2 -> scan toward the goal, 3+ -> 360
    uint8_t aim_leg_ = 0u;         // aim: 0 turning to the path, 1 waiting for the sonars
    uint8_t scan_leg_ = 0u;        // scan: 0 to one side of the centre, 1 sweep to the other
    float scan_half_rad_ = 0.0f;
    float probe_x_ = 1e3f;         // where the last probe was (same spot again: no-go mark)
    float probe_y_ = 1e3f;
    uint32_t probes_ = 0u;
    bool probe_scan_ = false;      // the scan running is a probe's (a guard stop marks its echo)
    size_t path_n_ = 0u;           // points in s_path_x/y (the path being aimed at / followed)
    float slow_f_ = 1.0f;          // sonar slow-down factor, rate limited

    // Recovery.
    uint8_t rec_step_ = 0u;        // 0 standing still, 1 asked PLAN, 2 doing its legs
    uint32_t rec_req_ = 0u;
    uint64_t rec_ask_us_ = 0ull;
    float rec_back_m_ = 0.0f;
    planning::escape_plan rec_way_{};
    uint8_t rec_leg_ = 0u;
    bool rec_spin_after_ = false;  // the legs end where a full turn is clear: look around, then plan
    uint32_t rec_start_mm_[k_sonars]{};  // sonar ranges when a recovery leg started (the guard trips on getting closer)
    uint32_t nogo_seq_ = 0u;

    // Task 3 line bench.
    perception::line_calib ln_cal_{};
    perception::line_position ln_pos_{};
    perception::line_events ln_ev_{};
    uint32_t ln_seq_ = 0u;        // last QTR read taken
    bool ln_go_ = false;
    bool ln_narrow_ = false;      // the last read: a narrow line under the row
    float ln_off_m_ = 0.0f;       // its offset (+ = left)
    uint8_t ln_jct_ = 0u;         // junctions seen
    planning::board_op ops_[planning::k_board_ops_max]{};  // the board run (board_solver.h)
    uint8_t op_n_ = 0u;
    uint8_t op_i_ = 0u;           // current op (a jct op is used up at its junction)
    char ln_kind_ = 'j';          // the running follow (board_follow)
    bool ln_turn_op_ = false;     // line_turn is a turn op (at a cell edge's midpoint), not a junction turn
    float half_w_m_ = 0.15f;      // grid, measured on the way
    float depth_m_ = 0.40f;
    char ln_next_ = 'X';          // X = no event yet; then L / R / B = turn after the stop, E = stand
    uint8_t ln_search_ = 0u;      // line_turn: 0 the junction turn, 1..3 the sweep legs
    bool ln_approach_next_ = false;  // the follow after this turn is an approach (lowercase route letter)
    float ln_edge_d_ = 0.0f;      // square event: travel where the QTR row met the square edge
    uint8_t pick_step_ = 0u;      // pickup step (pick_next)
    float pick_edge_m_ = 0.0f;    // axle -> square edge ahead when the approach stopped
    uint64_t pick_arm_us_ = 0ull; // pick_arm: when the servos reached their targets (0 = still moving)
    bool arm_task_ = false;       // Task 3 drives the servos (arm_servo_tick keeps them on)
};

}  // namespace perabot::app
