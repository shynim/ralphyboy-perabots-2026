// CTRL task (core 1, 5 ms): encoders + IMU -> pose_estimator -> shared pose_history; the Trial 1 sequence
// (ctrl_trial1.cpp) picks the move; primitives -> wheel_pi x2 -> motors. Path record (type 12) every tick of a run,
// ctrl snapshot at 100 Hz, pose (type 37, trial frame) at 20 Hz.
#include <cinttypes>
#include <cmath>

#include "ctrl.h"
#include "driver/gpio.h"

namespace perabot::app {

perabot::control::wheel_pi s_pi_left;
perabot::control::wheel_pi s_pi_right;
perabot::control::primitives s_prim;
perabot::estimation::pose_estimator s_est;
drive_cal s_drive_now = drive_cal_defaults();

namespace {

ctrl_loop s_ctrl;  // static, not on the 4 KB task stack

perabot::control::wheel_pi_gains wheel_gains() {
    perabot::control::wheel_pi_gains g{};
    g.kp = s_drive_now.pi_kp;
    g.ki = s_drive_now.pi_ki;
    g.ks_v = s_drive_now.ff_ks;
    g.kv_v_per_mps = s_drive_now.ff_kv;
    g.ka_v_per_mps2 = s_drive_now.ff_ka;
    g.max_volts = tuning::motor_rail_volts;
    g.max_integrator_volts = tuning::wheel_pi_max_integrator_volts;
    g.reverse_freeze_s = tuning::wheel_pi_reverse_freeze_s;
    return g;
}

// As the 5b path bench, except the turn rate (mapping needs <= 1 rad/s).
perabot::control::primitive_config primitive_cfg() {
    perabot::control::primitive_config c{};
    c.track_width_m = s_drive_now.track_m;
    c.max_linear_mps = tuning::max_wheel_speed_mps;
    c.max_angular_radps = k_turn_radps;
    c.linear_accel_mps2 = tuning::max_accel_mps2;
    c.angular_accel_radps2 = tuning::turn_accel_radps2;
    c.dist_tolerance_m = tuning::path_goal_tol_m;
    c.yaw_tolerance_rad = tuning::turn_heading_tol_rad;
    c.lookahead_m = tuning::pursuit_lookahead_max_m;
    c.default_timeout_us = 15000000ull;
    c.heading_kp_per_s = tuning::heading_kp_per_s;
    c.max_heading_corr_radps = tuning::max_heading_corr_radps;
    c.settle_s = tuning::primitive_settle_s;
    c.finish_timeout_s = tuning::primitive_finish_timeout_s;
    c.line_kp_rad_per_m = tuning::line_kp_rad_per_m;
    c.max_line_corr_rad = tuning::max_line_corr_rad;
    c.path_lookahead_min_m = tuning::pursuit_lookahead_min_m;
    c.max_lat_accel_mps2 = tuning::path_max_lat_accel_mps2;
    c.path_goal_gain_per_s = tuning::path_goal_gain_per_s;
    c.path_sharp_corner_rad = tuning::path_sharp_corner_rad;
    c.line_pp_gain = tuning::line_pp_gain;
    c.line_sensor_ahead_m = geometry::qtr_axle_forward_m;
    return c;
}

}  // namespace

// Task 2 drives faster, arcs through corners and ends turns within k_maze_yaw_tol_rad: a faster turn rate (the maze
// evidence pauses while turning anyway; Trial 1's mapping needs <= 1 rad/s), corners up to k_maze_sharp_rad followed
// as curves. Off = the Trial 1 limits.
void use_maze_limits(bool on) noexcept {
    perabot::control::primitive_config c = primitive_cfg();
    if (on) {
        c.max_angular_radps = k_maze_turn_radps;
        c.max_lat_accel_mps2 = k_maze_lat_accel_mps2;
        c.path_sharp_corner_rad = k_maze_sharp_rad;
        c.yaw_tolerance_rad = k_maze_yaw_tol_rad;
    }
    s_prim.set_config(c);
}

// Task 3: turns at k_line_turn_radps (also the line follower's steering cap), done within Task 2's 1.5 deg.
void use_board_limits(bool on) noexcept {
    perabot::control::primitive_config c = primitive_cfg();
    if (on) {
        c.max_angular_radps = k_line_turn_radps;
        c.yaw_tolerance_rad = k_maze_yaw_tol_rad;
    }
    s_prim.set_config(c);
}

namespace {

constexpr const char* k_sonar_names[k_sonars] = {"F", "FL", "FR", "L", "R"};

}  // namespace

void ctrl_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    s_ctrl.init();
    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_ctrl_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;
        s_ctrl.tick(now_us, period_us);
    }
}

void ctrl_loop::init() noexcept {
    win_.window_start_us = s_clock.now_us();
    taps_seen_ = s_btn2_taps.load();
    holds_seen_ = s_btn2_holds.load();
    holds1_seen_ = s_btn1_holds.load();
    btn1_taps_seen_ = s_btn1_taps.load();
    drive_req_seen_ = s_drive_bench_req.load();
    drive_next_seen_ = s_drive_bench_next.load();
    drive_abort_seen_ = s_drive_bench_abort.load();
    drive_cal_apply(s_drive_now);  // header defaults until TELEM's NVS load arrives (drive_tick)
}

// New drive calibration (idle only): wheel sizes into the encoders and the estimator, gains into wheel_pi, the
// track into the primitives and the estimator.
void ctrl_loop::drive_cal_apply(const drive_cal& c) noexcept {
    s_drive_now = c;
    drive_cal_crc_ = drive_cal_crc(c);
    s_encoders.set_wheel_diameters(c.wheel_d_left_m, c.wheel_d_right_m);
    s_pi_left.set_gains(wheel_gains());
    s_pi_right.set_gains(wheel_gains());
    s_prim.set_config(primitive_cfg());
    s_est.init(core::pose{}, c.track_m, 0.0f, 0.0f);
    s_est.set_wheel_scale(m_per_count_l(), m_per_count_r());
}

void ctrl_loop::tick(uint64_t now_us, uint64_t period_us) noexcept {
    t_ = tick_state{};
    t_.now_us = now_us;
    t_.now_ms = static_cast<uint32_t>(now_us / 1000ull);
    t_.period_us = period_us;
    t_.dt_s = static_cast<float>(period_us) * 1e-6f;
    t_.in_phase_us = now_us - phase_start_us_;

    sense();           // encoders, IMU -> pose (+ history, track)
    check_abort();     // ABORT button -> halted
    if (drive_tick()) {  // idle: new drive calibration; a dashboard drive bench owns the motors
        publish();
        return;
    }
    sequence();        // task select when idle, else the run's timed / answered phase changes
    take_plans();      // ask PLAN, take its paths
    step_primitive();  // the running move -> wheel speeds
    sonar_watch();     // slow down / stop / guard on the ultrasonics
    drive_wheels();    // slow factor -> wheel_pi -> motors
    next_step();       // a move finished: start the next
    publish();         // telemetry + loop stats
}

// ---------------------------------------------------------------- stages

void ctrl_loop::sense() noexcept {
    t_.ws = s_encoders.step(t_.now_us);
    core::imu_sample fresh{};
    if (s_imu_mbox.read(fresh)) imu_ = fresh;
    if (t_.now_us - imu_.timestamp_us > timing::stale_imu_us) imu_.status = core::sample_status::stale;
    t_.pose = s_est.step(t_.dt_s, t_.ws, imu_, corr_pending_ ? &corr_ : nullptr, t_.now_us);
    corr_pending_ = false;
    s_hist.push(t_.pose);
    if (localised_) trail_add(t_.pose);
    turned_rad_ += core::wrap_angle_rad(t_.pose.angle_rad - prev_yaw_rad_);
    prev_yaw_rad_ = t_.pose.angle_rad;
}

void ctrl_loop::check_abort() noexcept {
    if (ph_ != bench_phase::halted && gpio_get_level(static_cast<gpio_num_t>(pins::abort_btn_gpio)) == 0) {
        halt(t_.now_us, "ABORT button: motors off, mapping stopped");
    }
}

void ctrl_loop::step_primitive() noexcept {
    const bench_phase ph = ph_;
    t_.moving_phase = (ph == bench_phase::exit || ph == bench_phase::spin || ph == bench_phase::drive ||
                       ph == bench_phase::door || (ph == bench_phase::recover && rec_step_ == 2u) ||
                       (ph == bench_phase::aim && aim_leg_ == 0u) || ph == bench_phase::scan ||
                       ph == bench_phase::maze_turn || ph == bench_phase::maze_drive ||
                       ph == bench_phase::maze_read || ph == bench_phase::maze_back ||
                       ph == bench_phase::line_follow || ph == bench_phase::line_turn ||
                       ph == bench_phase::pick_move) &&
                      !t_.step_done;
    if (t_.moving_phase) {
        t_.po = s_prim.step(t_.pose, t_.dt_s, t_.now_us);
        if (ph == bench_phase::drive) {
            max_cross_m_ = std::fmax(max_cross_m_, std::fabs(s_prim.path_track().cross_track_m));
        }
    }
    t_.running = t_.moving_phase && t_.po.status == perabot::control::primitive_status::running;
}

// Ultrasonics while moving: slow down near echoes (drive), a confirmed one right ahead -> probe (turn +-50 deg so it
// can be placed); guards on recovery / aim / scan moves. Sets the rate-limited slow factor.
void ctrl_loop::sonar_watch() noexcept {
    const uint64_t now_us = t_.now_us;
    const uint32_t now_ms = t_.now_ms;
    const core::pose& pose = t_.pose;
    float want_slow = 1.0f;
    if (ph_ == bench_phase::drive && t_.running && s_prim.twist_vx_mps() > 0.02f) {
        float ahead = 1e9f;
        for (uint8_t id = 0u; id < 3u; ++id) {  // F, FL, FR: any echo slows (held until the next ping)
            const float d = sonar_m(id, now_ms, 1u, k_sonar_hold_ms);
            if (std::isfinite(d)) ahead = std::fmin(ahead, d);
        }
        if (ahead < k_sonar_slow_from_m) {
            const float f = (ahead - k_probe_m_by[0]) / (k_sonar_slow_from_m - k_probe_m_by[0]);
            want_slow = std::fmin(1.0f, std::fmax(k_sonar_slow_min, k_sonar_slow_min + (1.0f - k_sonar_slow_min) * f));
        }
        if (s_prim.path_track().remaining_m > k_sonar_stop_min_remaining_m) {
            for (uint8_t id = 0u; id < 3u; ++id) {
                const float d = sonar_m(id, now_ms, k_sonar_stop_streak);
                if (!(d < k_probe_m_by[id])) continue;
                char line[48];
                std::snprintf(line, sizeof(line), "probe: sonar %s %d mm", k_sonar_names[id],
                              static_cast<int>(std::lround(d * 1000.0f)));
                t_.running = false;
                start_probe(now_us, pose, id, d, line);
                break;
            }
        }
    }
    // Leaving START: something right ahead -> do the fix spin here (a spin is clear of a face 12 cm ahead of F).
    if (ph_ == bench_phase::exit && t_.running) {
        for (uint8_t id = 0u; id < 3u; ++id) {
            const float d = sonar_m(id, now_ms, k_sonar_stop_streak);
            if (!(d < k_exit_stop_m)) continue;
            t_.running = false;
            start_fix_spin(now_us, "exit stopped short (sonar): fix spin here");
            break;
        }
    }
    // Recovery legs: stop if a sonar on the moving side gets closer than the guard (the rear has none: backing
    // up follows the track). A turn swings the front, so all five count; driving forward, the front three.
    if (((ph_ == bench_phase::recover && rec_step_ == 2u) || ph_ == bench_phase::aim || ph_ == bench_phase::scan) &&
        t_.running) {
        const bool turning = s_prim.active_kind() == perabot::control::primitive_kind::turn_to;
        const bool forward = !turning && s_prim.twist_vx_mps() > 0.005f;
        const uint8_t ids = turning ? k_sonars : (forward ? 3u : 0u);
        for (uint8_t id = 0u; id < ids; ++id) {
            const float d = sonar_m(id, now_ms, k_sonar_stop_streak);
            const float guard = turning ? k_sonar_turn_guard_m : 0.045f;
            if (!(d < guard) || static_cast<uint32_t>(std::lround(d * 1000.0f)) + 10u > rec_start_mm_[id]) continue;
            char line[48];
            std::snprintf(line, sizeof(line), "guard: sonar %s %d mm", k_sonar_names[id],
                          static_cast<int>(std::lround(d * 1000.0f)));
            t_.running = false;
            // A probe's sweep cut short: the box was not placed yet, so mark where this sonar hears it, else the
            // replan sends the robot the same way again (run 7 Dec 135021).
            if (ph_ == bench_phase::scan && probe_scan_) nogo_at_echo(pose, id, d);
            recover(now_us, pose, line, false);
            break;
        }
    }
    // Rate-limited slow-down (no steps); back to 1 outside path following.
    if (ph_ != bench_phase::drive) want_slow = 1.0f;
    slow_f_ = (want_slow < slow_f_) ? std::fmax(want_slow, slow_f_ - k_slow_down_per_s * t_.dt_s)
                                    : std::fmin(want_slow, slow_f_ + k_slow_up_per_s * t_.dt_s);
}

void ctrl_loop::drive_wheels() noexcept {
    const uint64_t now_us = t_.now_us;
    const float dt_s = t_.dt_s;
    const core::wheel_sample& ws = t_.ws;
    const float slow = (ph_ == bench_phase::drive) ? slow_f_ : 1.0f;
    t_.tgt_l = t_.running ? slow * t_.po.target.left_speed_mps : 0.0f;
    t_.tgt_r = t_.running ? slow * t_.po.target.right_speed_mps : 0.0f;
    const float pos_l_m = static_cast<float>(ws.left_count) * m_per_count_l();
    const float pos_r_m = static_cast<float>(ws.right_count) * m_per_count_r();
    float volts_l = 0.0f;
    float volts_r = 0.0f;
    if (t_.running) {
        volts_l = s_pi_left.step(t_.tgt_l, ws.left_speed_mps, pos_l_m, dt_s);
        volts_r = s_pi_right.step(t_.tgt_r, ws.right_speed_mps, pos_r_m, dt_s);
    } else {
        fresh_wheels();
    }

    if (ph_ != bench_phase::halted) {
        core::wheel_target target{};
        target.issue_time_us = now_us;
        target.left_speed_mps = t_.tgt_l;
        target.right_speed_mps = t_.tgt_r;
        t_.out = s_motors.apply_wheel_targets(target, volts_l, volts_r, dt_s, now_us, s_pi_left.is_frozen(),
                                              s_pi_right.is_frozen());
        if (t_.out.dir_pending_left || t_.out.dir_pending_right) xTaskNotifyGive(s_sensor_io_handle);
        s_motors.step(now_us);
        if (t_.out.dir_timeout_fault || s_motors.health().state == core::health_state::health_failed) {
            halt(now_us, "FAULT: direction handshake timed out (>20 ms)");
        }
    }
}

void ctrl_loop::publish() noexcept {
    const uint64_t now_us = t_.now_us;
    const core::pose& pose = t_.pose;
    const bench_phase ph = ph_;
    // The robot's track for map_view / path_check (path.csv), every tick of a run.
    if (ph != bench_phase::waiting && ph != bench_phase::done && ph != bench_phase::halted &&
        ph != bench_phase::drive_bench) {
        const perabot::control::path_track_output& tr = s_prim.path_track();
        core::telem_path_sample m{};
        m.step = static_cast<uint16_t>(run_);
        m.phase = static_cast<uint8_t>(ph);
        m.limit = static_cast<uint8_t>(tr.limit);
        m.t_step_us = static_cast<uint32_t>(now_us - run_start_us_);
        m.x_m = pose.x_m;
        m.y_m = pose.y_m;
        m.yaw_rad = pose.angle_rad;
        m.cross_track_m = (ph == bench_phase::drive) ? tr.cross_track_m : 0.0f;
        m.remaining_m = (ph == bench_phase::drive) ? tr.remaining_m : 0.0f;
        m.vx_mps = t_.running ? s_prim.twist_vx_mps() : 0.0f;
        m.omega_radps = t_.running ? s_prim.twist_omega_radps() : 0.0f;
        m.carrot_x_m = tr.carrot_x_m;
        m.carrot_y_m = tr.carrot_y_m;
        m.speed_limit_mps = tr.speed_limit_mps;
        (void)s_ch_ctrl.push(now_us, core::telem_record_type::path_sample, &m, sizeof(m));
    }

    // Live view in the dashboard / telem_rx.py (100 Hz), pose for the Map tab (20 Hz).
    if (++tick_ % tuning::telem_ctrl_decimation == 0u) {
        core::telem_ctrl_snapshot s{};
        s.target_left_mps = t_.tgt_l;
        s.target_right_mps = t_.tgt_r;
        s.meas_left_mps = t_.ws.left_speed_mps;
        s.meas_right_mps = t_.ws.right_speed_mps;
        s.duty_left = t_.out.left_duty01;
        s.duty_right = t_.out.right_duty01;
        s.x_m = pose.x_m;
        s.y_m = pose.y_m;
        s.yaw_rad = pose.angle_rad;
        s.exec_us = static_cast<uint32_t>(s_clock.now_us() - now_us);
        s.period_us = static_cast<uint32_t>(t_.period_us);
        s.mode = static_cast<uint8_t>(ph);
        (void)s_ch_ctrl.push(now_us, core::telem_record_type::ctrl_snapshot, &s, sizeof(s));
    }
    if (localised_ && tick_ % 10u == 0u) {
        core::telem_pose p{};
        p.x_m = pose.x_m;
        p.y_m = pose.y_m;
        p.angle_rad = pose.angle_rad;
        p.speed_mps = pose.speed_mps;
        p.turn_rate_radps = pose.turn_rate_radps;
        p.quality = by_sonar_ ? 0.8f : 1.0f;
        p.trial_id = 1u;
        p.mission_state = static_cast<uint8_t>(ph);
        p.robot_mode = 0u;
        p.seq = ++pose_seq_;
        (void)s_ch_ctrl.push(now_us, core::telem_record_type::pose, &p, sizeof(p));
    }

    win_.items += 1u;
    if (imu_.timestamp_us > 0ull && now_us >= imu_.timestamp_us) win_.age(now_us - imu_.timestamp_us);
    win_.record(t_.period_us, timing::ctrl_period_us, k_ctrl_late_us, s_clock.now_us() - now_us);
    if (win_.due(now_us)) {
        push_health(s_ch_ctrl, now_us, s_motors.health());
        push_health(s_ch_ctrl, now_us, s_encoders.health());
        win_.publish(now_us, s_ch_ctrl);
    }
}

}  // namespace perabot::app
