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

// CTRL's own track (trial frame), a point every k_trail_step_m: the way back is known free (ctrl_trial1.cpp).
void trail_clear();
void trail_add(const core::pose& p);
// How far the robot can back up in a straight line along its own track (the rear has no sensor).
float trail_back_m(const core::pose& p);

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
    void task_select(bool tapped, bool held, bool spinning_up) noexcept;
    void start_run() noexcept;
    void run_phases() noexcept;
    void take_plans() noexcept;
    void next_step() noexcept;

    // ---- tasks 4 / 5: sensor-trust calibration (ctrl_calib.cpp)
    void calib_start(uint8_t mode) noexcept;
    void calib_step(bool tapped, bool held) noexcept;
    void calib_drive() noexcept;  // calib B spin: wheel targets (called from step_primitive)
    void calib_stop(uint64_t now_us) noexcept;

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
    void start_probe(uint64_t now_us, const core::pose& p, const char* why) noexcept;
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

    // Task select (button 2).
    uint8_t task_sel_ = 0u;            // 0 none (power-on), 1..3 picked by button 2 taps
    uint32_t taps_seen_ = 0u;
    uint32_t holds_seen_ = 0u;
    uint64_t spinup_since_us_ = 0ull;  // task 1 confirmed, waiting for the LiDAR rpm

    // Calibration (task 4).
    uint8_t calib_n_ = 0u;             // recordings made since power-on (the tag of the newest)
    uint64_t calib_until_us_ = 0ull;   // calib A: recording until then (0 = not recording)
    uint8_t calib_mode_ = 4u;          // 4 = A (still), 5 = B (spin)
    uint8_t spin_step_ = 0u;           // calib B: 0 idle, 1 still before, 2 spinning, 3 still after
    uint64_t spin_step_us_ = 0ull;
    float spin_from_rad_ = 0.0f;       // turned_rad_ when the spin started
    float spin_w_ = 0.0f;              // current spin rate (ramped)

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
};

}  // namespace perabot::app
