// Drive calibration from the dashboard (debug build, Robot-Dashboard Calibrate tab; 10 Dec).
// Idle: a new drive_cal from TELEM (NVS at boot, dashboard set / revert / defaults) is applied here.
// A bench request runs one of the old benches inside the app, with the same moves and records, so the dashboard runs
// the same fits on them:
//   1 motor ID  (apps/l2_motor_id, step 4a-2): 16 open-loop voltage steps, record 8 -> tools/motor_fit.py
//   2 odometry  (apps/l2_odom_calib, step 4c-1): 2 spins x 4 turns, 1 m forward, 1 m back with wheel_pi,
//               record 10 -> tools/calib_fit.py (+ the tape length of the forward move)
// It stops on: done, the dashboard's abort, the ABORT button (halt), the dashboard gone for 1 s, a motor fault.
#include "ctrl.h"

namespace perabot::app {

namespace {

// Motor ID: each level forward, then back (the robot stays near where it started), 1 s each, 1.2 s rest.
constexpr float k_id_volts[] = {1.0f, 1.5f, 2.0f, 2.5f, 3.0f, 3.5f, 4.0f, 5.0f};
constexpr uint32_t k_id_levels = sizeof(k_id_volts) / sizeof(k_id_volts[0]);
constexpr uint32_t k_id_runs = 2u * k_id_levels;
constexpr uint64_t k_id_run_us = 1000000ull;
constexpr uint64_t k_id_rest_us = 1200000ull;
enum : uint8_t { k_id_run = 1, k_id_rest = 2 };  // telem_motor_id_sample.phase (motor_fit.py RUN / REST)

float id_volts(uint32_t run_idx) {
    const float v = k_id_volts[run_idx / 2u];
    return (run_idx % 2u == 0u) ? v : -v;
}

// Odometry: as the 4c-1 bench. Spin distance per wheel uses the track in use now.
enum class od_kind : uint8_t { spin = 0, straight = 1 };
struct od_move {
    const char* name;
    od_kind kind;
    float sign_l;
    float sign_r;
    float speed_mps;
    float accel_mps2;
    bool wait;  // stop after it until "next" (dashboard, or a button 2 tap): time to measure with the tape
};
constexpr float k_spin_turns = 4.0f;
constexpr float k_straight_m = 1.0f;
constexpr od_move k_moves[] = {
    {"spinCCW", od_kind::spin, -1.0f, 1.0f, 0.15f, 0.5f, false},
    {"spinCW", od_kind::spin, 1.0f, -1.0f, 0.15f, 0.5f, true},
    {"fwd", od_kind::straight, 1.0f, 1.0f, 0.30f, 0.5f, true},
    {"back", od_kind::straight, -1.0f, -1.0f, 0.30f, 0.5f, true},
};
constexpr uint32_t k_move_count = sizeof(k_moves) / sizeof(k_moves[0]);
constexpr uint64_t k_od_settle_us = 500000ull;   // target 0 after the profile, the robot comes to rest
constexpr uint64_t k_od_rest_us = 1500000ull;    // still before the next move (IMU yaw at rest = the reference)
constexpr uint64_t k_bench_first_rest_us = 2000000ull;  // STBY settles, hands off
enum : uint8_t { k_od_move = 1, k_od_settle = 2, k_od_rest = 3, k_od_wait = 4 };  // calib_fit.py phases

constexpr uint64_t k_link_lost_us = 1000000ull;  // dead man: no dashboard for this long stops the bench

struct bench_state {
    uint8_t kind = 0u;  // 0 none, 1 motor ID, 2 odometry
    uint8_t phase = 0u;
    uint32_t idx = 0u;  // the current or next run / move
    uint64_t phase_start_us = 0ull;
    uint64_t move_start_us = 0ull;
    uint64_t rest_us = 0ull;
    uint64_t link_lost_since_us = 0ull;
    int32_t c0_l = 0;
    int32_t c0_r = 0;
    float yaw0_rad = 0.0f;
    float dist_m = 0.0f;  // per wheel, this move
};
bench_state s_b;  // CTRL only

struct profile_point {
    float speed_mps;
    float pos_m;
    bool finished;
};

// Trapezoid (a triangle if too short to reach speed) at time t since the move started.
profile_point profile_at(float speed_mps, float accel_mps2, float dist_m, float t_s) {
    float v_peak = speed_mps;
    float t_acc = v_peak / accel_mps2;
    float d_acc = 0.5f * accel_mps2 * t_acc * t_acc;
    if (2.0f * d_acc > dist_m) {
        v_peak = std::sqrt(accel_mps2 * dist_m);
        t_acc = v_peak / accel_mps2;
        d_acc = 0.5f * dist_m;
    }
    const float t_cruise = (dist_m - 2.0f * d_acc) / v_peak;
    const float t_end = 2.0f * t_acc + t_cruise;
    if (t_s <= 0.0f) return {0.0f, 0.0f, false};
    if (t_s < t_acc) return {accel_mps2 * t_s, 0.5f * accel_mps2 * t_s * t_s, false};
    if (t_s < t_acc + t_cruise) return {v_peak, d_acc + v_peak * (t_s - t_acc), false};
    if (t_s < t_end) {
        const float tr = t_end - t_s;
        return {accel_mps2 * tr, dist_m - 0.5f * accel_mps2 * tr * tr, false};
    }
    return {0.0f, dist_m, true};
}

// tenths as "-12.3" (no float printf needed).
void fmt_tenths(char* out, size_t n, float v) {
    const long t = std::lround(v * 10.0f);
    std::snprintf(out, n, "%s%ld.%ld", t < 0 ? "-" : "", std::labs(t) / 10, std::labs(t) % 10);
}

}  // namespace

bool ctrl_loop::drive_tick() noexcept {
    const uint64_t now_us = t_.now_us;
    if (ph_ != bench_phase::drive_bench) {
        if (s_b.kind != 0u) {  // ended by halt() (ABORT button, motor fault)
            s_b.kind = 0u;
            s_drive_bench_kind.store(0u);
        }
        const bool idle = (ph_ == bench_phase::waiting || ph_ == bench_phase::done || ph_ == bench_phase::halted) &&
                          spinup_since_us_ == 0ull;
        if (!idle) {
            drive_req_seen_ = s_drive_bench_req.load();  // asked while busy: dropped, never started later
            return false;
        }
        drive_cal c{};
        if (s_drive_cal_mbox.read(c) && drive_cal_crc(c) != drive_cal_crc_ && drive_cal_valid(c)) {
            drive_cal_apply(c);
            (void)s_ch_ctrl.push_text(now_us, "drive cal: new values in use");
        }
        const uint32_t req = s_drive_bench_req.load();
        if (req != drive_req_seen_) {
            drive_req_seen_ = req;
            drive_bench_start(static_cast<uint8_t>(req & 0x0Fu));
        }
        return ph_ == bench_phase::drive_bench;
    }

    s_ota_allow.store(false);
    const uint32_t ab = s_drive_bench_abort.load();
    if (ab != drive_abort_seen_) {
        drive_abort_seen_ = ab;
        s_motors.safe();
        drive_bench_end("drive bench: ABORTED");
        return true;
    }
    if (!s_pc_alive.load()) {
        if (s_b.link_lost_since_us == 0ull) s_b.link_lost_since_us = now_us;
        if (now_us - s_b.link_lost_since_us > k_link_lost_us) {
            s_motors.safe();
            drive_bench_end("drive bench: dashboard lost, stopped");
            return true;
        }
    } else {
        s_b.link_lost_since_us = 0ull;
    }
    if (s_b.kind == 1u) {
        drive_motor_id();
    } else {
        drive_odometry();
    }
    return true;
}

void ctrl_loop::drive_bench_start(uint8_t kind) noexcept {
    const uint64_t now_us = t_.now_us;
    if (kind != 1u && kind != 2u) return;
    if (s_ota.busy()) {
        (void)s_ch_ctrl.push_text(now_us, "OTA upload running: no bench");
        return;
    }
    s_b = bench_state{};
    s_b.kind = kind;
    s_b.phase = (kind == 1u) ? static_cast<uint8_t>(k_id_rest) : static_cast<uint8_t>(k_od_rest);
    s_b.phase_start_us = now_us;
    s_b.rest_us = k_bench_first_rest_us;
    drive_next_seen_ = s_drive_bench_next.load();
    drive_abort_seen_ = s_drive_bench_abort.load();
    taps_seen_ = s_btn2_taps.load();
    s_drive_bench_kind.store(kind);
    s_ota_allow.store(false);
    enter(bench_phase::drive_bench, now_us);
    fresh_wheels();
    motors_on(true);
    (void)s_ch_ctrl.push_text(now_us, kind == 1u ? "motor ID: 16 steps, clear 0.6 m fwd + back"
                                                 : "odometry: 2 spins x4, 1 m fwd, 1 m back");
}

void ctrl_loop::drive_bench_end(const char* why) noexcept {
    const uint64_t now_us = t_.now_us;
    fresh_wheels();
    motors_on(false);
    s_b.kind = 0u;
    s_drive_bench_kind.store(0u);
    enter(bench_phase::waiting, now_us);
    // Taps / holds made during the bench ("next" on button 2) must not select a task afterwards.
    taps_seen_ = s_btn2_taps.load();
    holds_seen_ = s_btn2_holds.load();
    btn1_taps_seen_ = s_btn1_taps.load();
    holds1_seen_ = s_btn1_holds.load();
    (void)s_ch_ctrl.push_text(now_us, why);
}

void ctrl_loop::drive_motor_id() noexcept {
    const uint64_t now_us = t_.now_us;
    const core::wheel_sample& ws = t_.ws;
    if (s_b.phase == k_id_rest && now_us - s_b.phase_start_us >= s_b.rest_us) {
        if (s_b.idx >= k_id_runs) {
            drive_bench_end("motor ID: DONE, fit in the dashboard");
            return;
        }
        s_b.phase = k_id_run;
        s_b.phase_start_us = now_us;
    }
    const float volts = (s_b.phase == k_id_run) ? id_volts(s_b.idx) : 0.0f;

    // Open loop: the volts go straight to the driver (slew limit off, deadband 0: board.cpp).
    const float nominal = (volts > 0.0f) ? 0.1f : (volts < 0.0f) ? -0.1f : 0.0f;  // only its sign matters
    core::wheel_target target{};
    target.issue_time_us = now_us;
    target.left_speed_mps = nominal;
    target.right_speed_mps = nominal;
    t_.out = s_motors.apply_wheel_targets(target, volts, volts, t_.dt_s, now_us, false, false);
    if (t_.out.dir_pending_left || t_.out.dir_pending_right) xTaskNotifyGive(s_sensor_io_handle);
    s_motors.step(now_us);
    if (t_.out.dir_timeout_fault || s_motors.health().state == core::health_state::health_failed) {
        halt(now_us, "FAULT: direction handshake timed out (>20 ms)");
        return;
    }

    core::telem_motor_id_sample m{};
    m.run = (s_b.phase == k_id_run) ? s_b.idx + 1u : s_b.idx;  // a rest belongs to the run before it
    m.t_run_us = static_cast<uint32_t>(now_us - s_b.phase_start_us);
    m.count_left = ws.left_count;
    m.count_right = ws.right_count;
    m.volts_left = volts;
    m.volts_right = volts;
    m.duty_left = t_.out.left_duty01 * (s_motors.applied_left_dir() == core::dir_state::dir_rev ? -1.0f : 1.0f);
    m.duty_right = t_.out.right_duty01 * (s_motors.applied_right_dir() == core::dir_state::dir_rev ? -1.0f : 1.0f);
    m.speed_left_mps = ws.left_speed_mps;
    m.speed_right_mps = ws.right_speed_mps;
    m.phase = s_b.phase;
    m.flags = static_cast<uint8_t>((t_.out.dir_pending_left ? 1u : 0u) | (t_.out.dir_pending_right ? 2u : 0u));
    (void)s_ch_ctrl.push(now_us, core::telem_record_type::motor_id_sample, &m, sizeof(m));

    if (s_b.phase == k_id_run && now_us - s_b.phase_start_us >= k_id_run_us) {
        char v[16];
        fmt_tenths(v, sizeof(v), volts);
        char line[48];
        std::snprintf(line, sizeof(line), "motor ID r%u/%u %s V", static_cast<unsigned>(s_b.idx + 1u),
                      static_cast<unsigned>(k_id_runs), v);
        (void)s_ch_ctrl.push_text(now_us, line);
        s_b.phase = k_id_rest;
        s_b.phase_start_us = now_us;
        s_b.rest_us = k_id_rest_us;
        ++s_b.idx;
    }
}

void ctrl_loop::drive_odometry() noexcept {
    const uint64_t now_us = t_.now_us;
    const core::wheel_sample& ws = t_.ws;
    const uint32_t nx = s_drive_bench_next.load();
    const uint32_t taps = s_btn2_taps.load();
    const bool next = nx != drive_next_seen_ || taps != taps_seen_;
    drive_next_seen_ = nx;
    taps_seen_ = taps;

    if (s_b.phase == k_od_wait && next) {
        s_b.phase = k_od_rest;
        s_b.phase_start_us = now_us;
        s_b.rest_us = k_bench_first_rest_us;
        (void)s_ch_ctrl.push_text(now_us, "odometry: next move in 2 s, hands off");
    }
    if (s_b.phase == k_od_rest && now_us - s_b.phase_start_us >= s_b.rest_us) {
        s_b.rest_us = k_od_rest_us;
        if (s_b.idx >= k_move_count) {
            drive_bench_end("odometry: DONE, enter the tape length");
            return;
        }
        const od_move& m = k_moves[s_b.idx];
        fresh_wheels();
        s_b.phase = k_od_move;
        s_b.phase_start_us = now_us;
        s_b.move_start_us = now_us;
        s_b.c0_l = ws.left_count;
        s_b.c0_r = ws.right_count;
        s_b.yaw0_rad = imu_.yaw_rad;
        s_b.dist_m = (m.kind == od_kind::spin) ? k_spin_turns * core::k_pi * s_drive_now.track_m : k_straight_m;
        char line[48];
        std::snprintf(line, sizeof(line), "m%u %s %d mm per wheel", static_cast<unsigned>(s_b.idx + 1u), m.name,
                      static_cast<int>(std::lround(s_b.dist_m * 1000.0f)));
        (void)s_ch_ctrl.push_text(now_us, line);
    }

    const od_move& mv = k_moves[(s_b.idx < k_move_count) ? s_b.idx : k_move_count - 1u];
    const float t_move_s = static_cast<float>(now_us - s_b.move_start_us) * 1e-6f;
    float target_mps = 0.0f;
    float target_pos_m = 0.0f;
    if (s_b.phase == k_od_move || s_b.phase == k_od_settle) {
        const profile_point p = profile_at(mv.speed_mps, mv.accel_mps2, s_b.dist_m, t_move_s);
        target_pos_m = p.pos_m;
        if (s_b.phase == k_od_move) target_mps = p.speed_mps;
        if (s_b.phase == k_od_move && p.finished) {
            s_b.phase = k_od_settle;
            s_b.phase_start_us = now_us;
        }
    }
    const float pos_l_m = static_cast<float>(ws.left_count - s_b.c0_l) * m_per_count_l();
    const float pos_r_m = static_cast<float>(ws.right_count - s_b.c0_r) * m_per_count_r();
    t_.tgt_l = mv.sign_l * target_mps;
    t_.tgt_r = mv.sign_r * target_mps;

    // Wheel loops only while the profile runs (as the 4c-1 bench).
    float volts_l = 0.0f;
    float volts_r = 0.0f;
    if (s_b.phase == k_od_move) {
        volts_l = s_pi_left.step(t_.tgt_l, ws.left_speed_mps, pos_l_m, t_.dt_s);
        volts_r = s_pi_right.step(t_.tgt_r, ws.right_speed_mps, pos_r_m, t_.dt_s);
    } else {
        fresh_wheels();
    }
    core::wheel_target target{};
    target.issue_time_us = now_us;
    target.left_speed_mps = t_.tgt_l;
    target.right_speed_mps = t_.tgt_r;
    t_.out = s_motors.apply_wheel_targets(target, volts_l, volts_r, t_.dt_s, now_us, s_pi_left.is_frozen(),
                                          s_pi_right.is_frozen());
    if (t_.out.dir_pending_left || t_.out.dir_pending_right) xTaskNotifyGive(s_sensor_io_handle);
    s_motors.step(now_us);
    if (t_.out.dir_timeout_fault || s_motors.health().state == core::health_state::health_failed) {
        halt(now_us, "FAULT: direction handshake timed out (>20 ms)");
        return;
    }

    core::telem_calib_sample c{};
    const bool in_move = s_b.phase == k_od_move || s_b.phase == k_od_settle;
    c.move = static_cast<uint16_t>(in_move ? s_b.idx + 1u : s_b.idx);
    c.phase = s_b.phase;
    c.kind = static_cast<uint8_t>(mv.kind);
    c.t_move_us = static_cast<uint32_t>(now_us - s_b.move_start_us);
    c.target_mps = target_mps;
    c.target_pos_m = target_pos_m;
    c.pos_left_m = pos_l_m;
    c.pos_right_m = pos_r_m;
    c.speed_left_mps = ws.left_speed_mps;
    c.speed_right_mps = ws.right_speed_mps;
    c.volts_left = volts_l;
    c.volts_right = volts_r;
    c.imu_yaw_rad = imu_.yaw_rad;
    c.imu_seq = imu_.seq;
    (void)s_ch_ctrl.push(now_us, core::telem_record_type::calib_sample, &c, sizeof(c));

    if (s_b.phase == k_od_settle && now_us - s_b.phase_start_us >= k_od_settle_us) {
        char yaw[16];
        char dl[16];
        char dr[16];
        fmt_tenths(yaw, sizeof(yaw), (imu_.yaw_rad - s_b.yaw0_rad) * core::k_rad_to_deg);
        fmt_tenths(dl, sizeof(dl), pos_l_m * 1000.0f);
        fmt_tenths(dr, sizeof(dr), pos_r_m * 1000.0f);
        char line[96];  // push_text keeps 47
        std::snprintf(line, sizeof(line), "m%u yaw %s L %s R %s", static_cast<unsigned>(s_b.idx + 1u), yaw, dl, dr);
        (void)s_ch_ctrl.push_text(now_us, line);
        s_b.phase_start_us = now_us;
        if (mv.wait) {
            s_b.phase = k_od_wait;
            (void)s_ch_ctrl.push_text(now_us, (mv.kind == od_kind::straight && mv.sign_l > 0.0f)
                                                  ? "MEASURE the fwd distance, then Next"
                                                  : "stopped: Next for the next move");
        } else {
            s_b.phase = k_od_rest;
        }
        ++s_b.idx;
    }
}

}  // namespace perabot::app
