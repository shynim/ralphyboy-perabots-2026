// CTRL's Trial 1 sequence (see main/README.md for the phases): task select on button 2, the run's phases, the
// paths from PLAN, recovery, and the next move when one finishes. Called from ctrl_loop::tick (ctrl_task.cpp).
#include <cinttypes>
#include <cmath>
#include <cstring>

#include "ctrl.h"

namespace perabot::app {

namespace {

float s_path_x[tuning::max_path_points];  // CTRL's copy of the path it follows
float s_path_y[tuning::max_path_points];

float s_trail_x[k_trail_n];
float s_trail_y[k_trail_n];
size_t s_trail_head = 0u;  // next slot
size_t s_trail_len = 0u;

const char* phase_name(bench_phase ph) {
    switch (ph) {
        case bench_phase::exit: return "exit";
        case bench_phase::spin: return "spin";
        case bench_phase::drive: return "path";
        case bench_phase::door: return "door";
        case bench_phase::recover: return "recover";
        case bench_phase::aim: return "aim";
        case bench_phase::scan: return "scan";
        default: return "move";
    }
}

}  // namespace

// ---------------------------------------------------------------- the robot's own track

void trail_clear() {
    s_trail_head = 0u;
    s_trail_len = 0u;
}

void trail_add(const core::pose& p) {
    if (s_trail_len > 0u) {
        const size_t last = (s_trail_head + k_trail_n - 1u) % k_trail_n;
        if (std::hypot(p.x_m - s_trail_x[last], p.y_m - s_trail_y[last]) < k_trail_step_m) return;
    }
    s_trail_x[s_trail_head] = p.x_m;
    s_trail_y[s_trail_head] = p.y_m;
    s_trail_head = (s_trail_head + 1u) % k_trail_n;
    if (s_trail_len < k_trail_n) ++s_trail_len;
}

// Track points behind the robot within 2.5 cm of the line, newest first, until the track turns away.
float trail_back_m(const core::pose& p) {
    const float c = std::cos(p.angle_rad);
    const float s = std::sin(p.angle_rad);
    float limit = 0.0f;
    for (size_t k = 0u; k < s_trail_len; ++k) {
        const size_t i = (s_trail_head + k_trail_n - 1u - k) % k_trail_n;
        const float dx = s_trail_x[i] - p.x_m;
        const float dy = s_trail_y[i] - p.y_m;
        const float behind = -(dx * c + dy * s);
        const float side = std::fabs(-dx * s + dy * c);
        if (behind < 0.01f && limit == 0.0f) continue;  // points ahead (after an earlier back-up) or under it
        if (side > 0.025f || behind < limit - 0.02f) break;
        limit = std::fmax(limit, behind);
        if (limit >= k_back_max_m) return k_back_max_m;
    }
    return limit;
}

// ---------------------------------------------------------------- actions

void ctrl_loop::enter(bench_phase next, uint64_t now_us) noexcept {
    ph_ = next;
    phase_start_us_ = now_us;
    s_phase.store(static_cast<uint8_t>(next));
}

void ctrl_loop::motors_on(bool on) noexcept {
    s_stby_want.store(on);
    if (s_sensor_io_handle != nullptr) xTaskNotifyGive(s_sensor_io_handle);
}

void ctrl_loop::halt(uint64_t now_us, const char* why) noexcept {
    enter(bench_phase::halted, now_us);
    s_driving.store(false);
    s_mapping.store(false);
    s_collect.store(false);
    s_calib_tag.store(0u);
    calib_until_us_ = 0ull;
    spin_step_ = 0u;
    s_motors.safe();
    motors_on(false);
    (void)s_ch_ctrl.push_text(now_us, why);
}

void ctrl_loop::fresh_wheels() noexcept {
    s_pi_left.reset();
    s_pi_right.reset();
}

void ctrl_loop::ask_plan(uint64_t now_us, uint64_t delay_us) noexcept {
    enter(bench_phase::plan, now_us);
    plan_asked_ = false;
    plan_ask_after_us_ = now_us + delay_us;
}

void ctrl_loop::recover(uint64_t now_us, const core::pose& p, const char* why, bool nogo) noexcept {
    s_driving.store(false);
    ++recoveries_;
    rec_step_ = 0u;
    enter(bench_phase::recover, now_us);
    if (nogo) {
        nogo_msg m{++nogo_seq_, p.x_m + k_nogo_ahead_m * std::cos(p.angle_rad),
                   p.y_m + k_nogo_ahead_m * std::sin(p.angle_rad)};
        s_nogo_mbox.write(m);
    }
    char line[64];
    std::snprintf(line, sizeof(line), "recover %" PRIu32 ": %s", recoveries_, why);
    (void)s_ch_ctrl.push_text(now_us, line);
}

void ctrl_loop::look_spin(uint64_t now_us, const core::pose& p, const char* what) noexcept {
    turned_rad_ = 0.0f;
    s_prim.start_turn_by(p, k_spin_rad, k_spin_radps, now_us, k_spin_timeout_us);
    fresh_wheels();
    enter(bench_phase::spin, now_us);
    (void)s_ch_ctrl.push_text(now_us, what);
}

void ctrl_loop::note_sonar_start(uint64_t now_us) noexcept {
    for (uint8_t id = 0u; id < k_sonars; ++id) {
        const float d = sonar_m(id, static_cast<uint32_t>(now_us / 1000ull), 1u);
        rec_start_mm_[id] = std::isfinite(d) ? static_cast<uint32_t>(std::lround(d * 1000.0f)) : 100000u;
    }
}

void ctrl_loop::start_drive(uint64_t now_us) noexcept {
    s_prim.start_follow_path(s_path_x, s_path_y, path_n_, k_drive_mps, now_us, k_path_timeout_us);
    fresh_wheels();
    max_cross_m_ = 0.0f;
    enter(bench_phase::drive, now_us);
    (void)s_ch_ctrl.push_text(now_us, "drive: to the door");
}

void ctrl_loop::go_path(uint64_t now_us, const core::pose& p) noexcept {
    size_t k = 1u;
    while (k + 1u < path_n_ && std::hypot(s_path_x[k] - p.x_m, s_path_y[k] - p.y_m) < 0.05f) ++k;
    const float h0 = std::atan2(s_path_y[k] - p.y_m, s_path_x[k] - p.x_m);
    s_driving.store(true);
    if (path_n_ >= 2u && std::fabs(core::wrap_angle_rad(h0 - p.angle_rad)) > k_aim_min_rad) {
        s_prim.start_turn_to(p, h0, k_spin_radps, now_us, k_move_timeout_us);
        fresh_wheels();
        note_sonar_start(now_us);
        aim_leg_ = 0u;
        enter(bench_phase::aim, now_us);
        char line[48];
        std::snprintf(line, sizeof(line), "aim: turn %+d deg to the path",
                      static_cast<int>(std::lround(core::wrap_angle_rad(h0 - p.angle_rad) * core::k_rad_to_deg)));
        (void)s_ch_ctrl.push_text(now_us, line);
        return;
    }
    start_drive(now_us);
}

void ctrl_loop::after_escape(uint64_t now_us, const core::pose& p) noexcept {
    if (plan_fails_ >= 3u) {
        look_spin(now_us, p, "recover: plans keep failing, full look-around");
    } else if (plan_fails_ == 2u) {
        const float b = std::atan2(k_goal_y_m - p.y_m, k_approach_x_m - p.x_m);
        s_prim.start_turn_to(p, b - k_scan_half_rad, k_recover_turn_radps, now_us, k_move_timeout_us);
        fresh_wheels();
        note_sonar_start(now_us);
        scan_leg_ = 0u;
        enter(bench_phase::scan, now_us);
        (void)s_ch_ctrl.push_text(now_us, "scan: front sonars across the goal side, +-45 deg");
    } else {
        (void)s_ch_ctrl.push_text(now_us, "recover: clear, replanning");
        ask_plan(now_us, 0ull);
    }
}

void ctrl_loop::start_localise(uint64_t now_us) noexcept {
    s_loc_last_try.store(loc_tries_ + 1u >= k_max_loc_tries);
    s_collect.store(true);
    enter(bench_phase::localise, now_us);
}

size_t ctrl_loop::take_path(const plan_msg& pm) noexcept {
    const size_t n = (pm.n <= tuning::max_path_points) ? pm.n : tuning::max_path_points;
    std::memcpy(s_path_x, pm.x_m, n * sizeof(float));
    std::memcpy(s_path_y, pm.y_m, n * sizeof(float));
    return n;
}

// ---------------------------------------------------------------- sequence

// Button 2: taps pick the task (1 -> 2 -> 3 -> 1, blink red / green / blue), a 1 s hold confirms it (double white
// blink). Task 1 then spins the LiDAR up and starts once its rpm is in band. While a run is on: its phases.
void ctrl_loop::sequence() noexcept {
    const uint32_t taps = s_btn2_taps.load();
    const uint32_t holds = s_btn2_holds.load();
    const bool tapped = taps != taps_seen_;
    const bool held = holds != holds_seen_;
    taps_seen_ = taps;
    holds_seen_ = holds;
    const bool idle = ph_ == bench_phase::waiting || ph_ == bench_phase::done || ph_ == bench_phase::halted;
    const bool spinning_up = spinup_since_us_ != 0ull;
    s_ota_allow.store(idle && !spinning_up && !tapped && !held);
    if (idle && !spinning_up) {
        s_lidar_on.store(false);
        s_sonar_on.store(false);
    }
    if (ph_ == bench_phase::calib) {
        calib_step(tapped, held);
    } else if (idle) {
        task_select(tapped, held, spinning_up);
    } else {
        run_phases();
    }
}

void ctrl_loop::task_select(bool tapped, bool held, bool spinning_up) noexcept {
    const uint64_t now_us = t_.now_us;
    if (!spinning_up && tapped) {
        task_sel_ = static_cast<uint8_t>(task_sel_ % k_task_count + 1u);
        post_led_event((task_sel_ == 5u) ? led_event::task5
                       : (task_sel_ == 4u) ? led_event::task4 : static_cast<led_event>(task_sel_));
        if (ph_ != bench_phase::waiting) enter(bench_phase::waiting, now_us);  // the old result's LED goes off
        char line[48];
        std::snprintf(line, sizeof(line), "task %u selected: hold button 2 to confirm", task_sel_);
        (void)s_ch_ctrl.push_text(now_us, line);
    } else if (!spinning_up && held) {
        if (task_sel_ == 0u) {
            post_led_event(led_event::refused);
            (void)s_ch_ctrl.push_text(now_us, "no task selected: tap button 2 first");
        } else if (s_ota.busy()) {
            post_led_event(led_event::refused);
            (void)s_ch_ctrl.push_text(now_us, "OTA upload running: no start");
        } else if (task_sel_ == 4u || task_sel_ == 5u) {
            post_led_event(led_event::confirm);
            calib_start(task_sel_);
        } else if (task_sel_ != 1u) {
            post_led_event(led_event::confirm);
            char line[48];
            std::snprintf(line, sizeof(line), "task %u confirmed: not written yet", task_sel_);
            (void)s_ch_ctrl.push_text(now_us, line);
        } else {
            post_led_event(led_event::confirm);
            s_lidar_on.store(true);
            s_sonar_on.store(true);
            spinup_since_us_ = now_us;
            (void)s_ch_ctrl.push_text(now_us, "task 1 confirmed: LiDAR spinning up");
        }
    } else if (spinning_up) {
        if (now_us - spinup_since_us_ > k_spinup_timeout_us) {
            spinup_since_us_ = 0ull;
            s_lidar_on.store(false);
            s_sonar_on.store(false);
            post_led_event(led_event::refused);
            char a[16];
            char line[64];
            fmt_tenths(a, sizeof(a), static_cast<int32_t>(s_lidar_rpm_x10.load()));
            std::snprintf(line, sizeof(line), "LIDAR rpm %s not in band after 10 s: not started", a);
            (void)s_ch_ctrl.push_text(now_us, line);
        } else if (lidar_rpm_ok() && now_us - spinup_since_us_ >= k_spinup_min_us) {
            start_run();
        }
    }
}

// Task 1: a new run from the robot where it stands.
void ctrl_loop::start_run() noexcept {
    const uint64_t now_us = t_.now_us;
    spinup_since_us_ = 0ull;
    // Not localised yet: the estimator's own frame (the robot at the touch) until the START fix.
    s_est.init(core::pose{}, geometry::wheel_track_m, -imu_.yaw_rad, 0.0f);
    s_hist.clear();
    s_driving.store(false);
    s_mapping.store(false);
    localised_ = false;
    prev_yaw_rad_ = 0.0f;
    recoveries_ = 0u;
    replans_ = 0u;
    loc_tries_ = 0u;
    plan_fails_ = 0u;
    trail_clear();
    ++run_;
    run_start_us_ = now_us;
    enter(bench_phase::rest, now_us);
    motors_on(true);
    char line[48];
    std::snprintf(line, sizeof(line), "START run %" PRIu32 ": hands off, 2 s", run_);
    (void)s_ch_ctrl.push_text(now_us, line);
}

// Phase changes on time or on an answer from PLAN: rest -> localise -> locating -> map -> exit, recovery steps 0
// and 1, the look check.
void ctrl_loop::run_phases() noexcept {
    const uint64_t now_us = t_.now_us;
    const uint64_t in_phase_us = t_.in_phase_us;
    const core::pose& pose = t_.pose;
    if (ph_ == bench_phase::rest && in_phase_us >= k_first_rest_us) {
        start_localise(now_us);
        (void)s_ch_ctrl.push_text(now_us, "localise: 3 s still, LiDAR + sonars");
    } else if (ph_ == bench_phase::localise && in_phase_us >= k_localise_us) {
        s_collect.store(false);
        s_loc_request.fetch_add(1u);
        enter(bench_phase::locating, now_us);
    } else if (ph_ == bench_phase::locating) {
        loc_result lr{};
        exit_msg em{};
        const uint32_t want = s_loc_request.load();
        if (s_loc_mbox.read(lr) && lr.seq == want && s_exit_mbox.read(em) && em.seq == want) {
            ++loc_tries_;
            if (!lr.ok && loc_tries_ < k_max_loc_tries) {
                start_localise(now_us);
                (void)s_ch_ctrl.push_text(now_us, "not localised: 3 s more, trying again");
            } else if (!lr.ok) {
                halt(now_us, "no LiDAR points at all: check the LiDAR");
            } else {
                // The trial frame from now on: heading offset = fixed heading - IMU yaw now.
                core::pose p{};
                p.x_m = lr.x_m;
                p.y_m = lr.y_m;
                p.angle_rad = lr.angle_rad;
                s_est.init(p, geometry::wheel_track_m, lr.angle_rad - imu_.yaw_rad, 0.0f);
                s_hist.clear();
                prev_yaw_rad_ = lr.angle_rad;
                localised_ = true;
                by_sonar_ = lr.by_sonar;
                way_ = em.way;
                s_map_epoch.fetch_add(1u);
                s_mapping.store(true);
                enter(bench_phase::map, now_us);
            }
        } else if (in_phase_us >= k_locate_wait_us) {
            start_localise(now_us);
            (void)s_ch_ctrl.push_text(now_us, "no START answer within 5 s: trying again");
        }
    } else if (ph_ == bench_phase::map && in_phase_us >= k_map_still_us) {
        if (way_.ok) {
            exit_leg_ = 0u;
            enter(bench_phase::exit, now_us);
            t_.step_done = true;  // start the first leg in next_step
        } else {
            recover(now_us, pose, "no way out of the corner found", false);
        }
    } else if (ph_ == bench_phase::recover && rec_step_ == 0u && in_phase_us >= k_recover_still_us) {
        rec_back_m_ = trail_back_m(pose);
        s_escape_back_mm.store(static_cast<uint32_t>(std::lround(rec_back_m_ * 1000.0f)));
        rec_req_ = s_escape_request.fetch_add(1u) + 1u;
        rec_ask_us_ = now_us;
        rec_step_ = 1u;
    } else if (ph_ == bench_phase::recover && rec_step_ == 1u) {
        escape_msg em{};
        if (s_escape_mbox.read(em) && em.seq == rec_req_) {
            const uint32_t now_ms = t_.now_ms;
            if (em.way.spin_here) {
                after_escape(now_us, pose);
            } else if (em.way.ok) {
                rec_way_ = em.way;
                rec_spin_after_ = true;
                rec_leg_ = 0u;
                rec_step_ = 2u;
                t_.step_done = true;
            } else if (rec_back_m_ >= 0.03f) {
                rec_way_ = planning::escape_plan{true, false, -std::fmin(rec_back_m_, 0.08f), 0.0f, 0.0f, 0.0f};
                rec_spin_after_ = false;
                rec_leg_ = 0u;
                rec_step_ = 2u;
                t_.step_done = true;
                (void)s_ch_ctrl.push_text(now_us, "recover: backing up along the track");
            } else {
                // Wiggle toward the side the sonars say is open (no echo = open), then ask again.
                auto open_m = [&](uint8_t id) {
                    const float d = sonar_m(id, now_ms, 1u);
                    return std::isfinite(d) ? d : tuning::sonar_max_range_m;
                };
                const float left = std::fmin(open_m(1u), open_m(3u));
                const float right = std::fmin(open_m(2u), open_m(4u));
                const float best = std::fmax(left, right);
                if (best > 0.08f) {
                    const float dir = (left >= right) ? 1.0f : -1.0f;
                    rec_way_ = planning::escape_plan{true, false, 0.0f, dir * k_wiggle_rad, 0.0f, 0.0f};
                    rec_spin_after_ = false;
                    rec_leg_ = 0u;
                    rec_step_ = 2u;
                    t_.step_done = true;
                    (void)s_ch_ctrl.push_text(now_us, dir > 0.0f ? "recover: wiggle left" : "recover: wiggle right");
                } else {
                    recover(now_us, pose, "boxed in: waiting for the sonars", false);
                }
            }
        } else if (now_us - rec_ask_us_ >= k_escape_wait_us) {
            rec_step_ = 0u;
            enter(bench_phase::recover, now_us);
        }
    } else if (ph_ == bench_phase::look) {
        const uint32_t ans = s_look_answer.load();
        if ((ans >> 1) == look_req_) {
            if ((ans & 1u) != 0u) {
                look_spin(now_us, pose, "spin: 360 deg look-around");
            } else {
                (void)s_ch_ctrl.push_text(now_us, "look-around skipped: cube too near");
                ask_plan(now_us, 0ull);
            }
        } else if (in_phase_us >= k_look_wait_us) {
            ask_plan(now_us, 0ull);
        }
    }
}

// Ask PLAN once the delay is over; take its paths (plan phase: drive or aim; aim: re-aim; drive: follow the
// replan), or recover when it has none.
void ctrl_loop::take_plans() noexcept {
    const uint64_t now_us = t_.now_us;
    const core::pose& pose = t_.pose;
    if (ph_ == bench_phase::plan && !plan_asked_ && now_us >= plan_ask_after_us_) {
        plan_asked_ = true;
        s_plan_request.fetch_add(1u);
    }

    const plan_msg* pm = nullptr;
    (void)s_plans->acquire_read(pm);
    const bool new_plan = pm != nullptr && pm->seq != 0u && pm->seq != last_plan_seq_;
    if (new_plan) last_plan_seq_ = pm->seq;
    if (ph_ == bench_phase::plan && plan_asked_) {
        if (new_plan && pm->ok) {
            path_n_ = take_path(*pm);
            plan_fails_ = 0u;
            go_path(now_us, pose);
        } else if (new_plan) {
            ++plan_fails_;
            recover(now_us, pose, "no path (PLAN says why)", false);
        } else if (now_us - plan_ask_after_us_ >= k_plan_wait_us) {
            ++plan_fails_;
            recover(now_us, pose, "no plan within 3 s", false);
        }
    } else if (ph_ == bench_phase::aim && new_plan) {  // PLAN replanned while aiming: face the new path
        if (pm->ok) {
            path_n_ = take_path(*pm);
            go_path(now_us, pose);
        } else {
            ++plan_fails_;
            recover(now_us, pose, "replan failed (PLAN says why)", false);
        }
    } else if (ph_ == bench_phase::aim && aim_leg_ == 1u && t_.in_phase_us >= k_aim_dwell_us) {
        start_drive(now_us);
    } else if (ph_ == bench_phase::drive && new_plan) {
        if (pm->ok) {
            path_n_ = take_path(*pm);
            s_prim.update_path(s_path_x, s_path_y, path_n_);
            ++replans_;
        } else {
            ++plan_fails_;
            recover(now_us, pose, "replan failed (PLAN says why)", false);
        }
    }
}

// A move finished (or a phase asked for its first move): start the next leg / phase; settle -> done.
void ctrl_loop::next_step() noexcept {
    const uint64_t now_us = t_.now_us;
    const core::pose& pose = t_.pose;
    const bench_phase ph = ph_;
    const bool finished = (t_.moving_phase && !t_.running && ph != bench_phase::halted && ph != bench_phase::plan &&
                           !(ph == bench_phase::recover && rec_step_ != 2u) &&
                           !(ph == bench_phase::aim && aim_leg_ != 0u)) ||
                          t_.step_done;
    if (finished) {
        const bool ok = t_.step_done || t_.po.status == perabot::control::primitive_status::completed;
        char a[32];
        char b[32];
        char c[32];
        char line[160];  // real lines are < 47 chars (push_text keeps 47)
        if (!ok) {
            std::snprintf(line, sizeof(line), "%s timed out", phase_name(ph));
            recover(now_us, pose, line, false);
        } else if (ph == bench_phase::recover) {
            bool started = false;
            while (!started && rec_leg_ < 3u) {
                const uint8_t leg = rec_leg_++;
                if (leg == 0u && std::fabs(rec_way_.first_m) > 1e-3f) {
                    s_prim.start_drive_distance(pose, rec_way_.first_m, k_recover_mps, now_us, k_move_timeout_us);
                    started = true;
                } else if (leg == 1u && std::fabs(rec_way_.turn_rad) > 1e-3f) {
                    s_prim.start_turn_by(pose, rec_way_.turn_rad, k_recover_turn_radps, now_us, k_move_timeout_us);
                    started = true;
                } else if (leg == 2u && std::fabs(rec_way_.second_m) > 1e-3f) {
                    s_prim.start_drive_distance(pose, rec_way_.second_m, k_recover_mps, now_us, k_move_timeout_us);
                    started = true;
                }
            }
            if (started) {
                fresh_wheels();
                note_sonar_start(now_us);
            } else if (rec_spin_after_) {
                after_escape(now_us, pose);
            } else {
                recover(now_us, pose, "asking again", false);
            }
        } else if (ph == bench_phase::exit) {
            bool started = false;
            while (!started && exit_leg_ < 3u) {
                const uint8_t leg = exit_leg_++;
                if (leg == 0u && std::fabs(way_.first_m) > 1e-3f) {
                    s_prim.start_drive_distance(pose, way_.first_m, k_exit_mps, now_us, k_move_timeout_us);
                    started = true;
                } else if (leg == 1u && std::fabs(way_.turn_rad) > 1e-3f) {
                    s_prim.start_turn_by(pose, way_.turn_rad, k_turn_radps, now_us, k_move_timeout_us);
                    started = true;
                } else if (leg == 2u && std::fabs(way_.second_m) > 1e-3f) {
                    s_prim.start_drive_distance(pose, way_.second_m, k_exit_mps, now_us, k_move_timeout_us);
                    started = true;
                }
            }
            if (started) {
                fresh_wheels();
                enter(bench_phase::exit, now_us);
            } else {
                look_req_ = s_look_request.fetch_add(1u) + 1u;
                enter(bench_phase::look, now_us);
            }
        } else if (ph == bench_phase::aim) {  // facing the path: let the sonars look before driving
            aim_leg_ = 1u;
            enter(bench_phase::aim, now_us);
        } else if (ph == bench_phase::scan && scan_leg_ == 0u) {
            scan_leg_ = 1u;
            s_prim.start_turn_by(pose, 2.0f * k_scan_half_rad, k_recover_turn_radps, now_us, k_move_timeout_us);
            fresh_wheels();
            note_sonar_start(now_us);
            enter(bench_phase::scan, now_us);
        } else if (ph == bench_phase::scan) {
            (void)s_ch_ctrl.push_text(now_us, "scan done, planning");
            ask_plan(now_us, 0ull);
        } else if (ph == bench_phase::spin) {
            fmt_tenths(a, sizeof(a), static_cast<int32_t>(std::lround(turned_rad_ * core::k_rad_to_deg * 10.0f)));
            std::snprintf(line, sizeof(line), "spin %s deg, planning", a);
            (void)s_ch_ctrl.push_text(now_us, line);
            ask_plan(now_us, 0ull);
        } else if (ph == bench_phase::drive) {
            s_driving.store(false);
            fmt_tenths(c, sizeof(c), static_cast<int32_t>(std::lround(max_cross_m_ * 1e4f)));
            std::snprintf(line, sizeof(line), "at the door, cross max %s mm", c);
            (void)s_ch_ctrl.push_text(now_us, line);
            door_leg_ = 0u;
            s_prim.start_turn_to(pose, 0.0f, k_turn_radps, now_us, k_move_timeout_us);
            fresh_wheels();
            enter(bench_phase::door, now_us);
        } else if (ph == bench_phase::door && door_leg_ == 0u) {
            door_leg_ = 1u;
            s_prim.start_drive_distance(pose, k_goal_x_m - pose.x_m, k_door_mps, now_us, k_move_timeout_us);
            fresh_wheels();
            enter(bench_phase::door, now_us);
        } else if (ph == bench_phase::door) {
            // End error vs the goal (+ = past it / left of it).
            fmt_tenths(a, sizeof(a), static_cast<int32_t>(std::lround((pose.x_m - k_goal_x_m) * 1e4f)));
            fmt_tenths(b, sizeof(b), static_cast<int32_t>(std::lround((pose.y_m - k_goal_y_m) * 1e4f)));
            std::snprintf(line, sizeof(line), "GOAL: end %s %s mm", a, b);
            (void)s_ch_ctrl.push_text(now_us, line);
            std::snprintf(line, sizeof(line), "replans %" PRIu32 ", recoveries %" PRIu32 ", %.1f s", replans_,
                          recoveries_, static_cast<double>(now_us - run_start_us_) * 1e-6);
            (void)s_ch_ctrl.push_text(now_us, line);
            enter(bench_phase::settle, now_us);
        }
    } else if (ph == bench_phase::settle && t_.in_phase_us >= k_settle_us) {
        s_mapping.store(false);
        motors_on(false);
        enter(bench_phase::done, now_us);
        char line[64];
        std::snprintf(line, sizeof(line), "DONE (start by %s): hold button 2 to run again", by_sonar_ ? "sonar" : "lidar");
        (void)s_ch_ctrl.push_text(now_us, line);
    }
}

}  // namespace perabot::app
