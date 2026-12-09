// Task 3: Trial 3 (the Nine-Point Board). Button 2 tap = go / stop, hold 2 = end. LED index 0 blue. Needs the line
// calibration (calib 2) and the arm calibration (calib 3); the servos stay powered from the first arm move to the end
// (user, 9 Dec). Start: on the line before the collection crossing, heading toward the board.
// Clues (k_board_test_clues for now) -> planning::board_solve (side, winning cell) -> board_program: a list of ops
// (board_solver.h), run here, printed as "ops: ..." (jct letter, '-' dist, 't'+L/R turn, P place, E end).
// Line following (step 1): perception::line_events finds junctions by topology (the home board's lengths differ).
// A junction with more than one way on uses up the current jct op's letter (S drives on; L R B: the axle stops on
// its centre, IMU turn, the line must then be within 15 mm of the row centre, else a +-20 deg sweep); one way on (a
// corner) is taken without one. "jct N: LSR -> X ##......". A jct op marked w / d measures the leg it ends (half a
// cell width / a cell depth) for the dist and place ops.
// Pickup (step 2, no rear sensor): a lowercase letter = slow approach; the line running into the square (all 8
// channels alike) stops it ("square at D mm m0.xx"): back off, turn 180, lift down + grip open, reverse onto the piece
// (+ push), grip, lift up. Place: reverse half a depth - grip depth into the cell behind, lift down, grip snaps open,
// drive back out to the line (clear of the piece), grip close, lift up. The arm starts up + closed; Task 3 moves glide at k_servo_slew_task_us_per_s. End: the line into the END square, the axle k_end_axle_in_m inside, stand.
#include "ctrl.h"

namespace perabot::app {

namespace {

constexpr float k_pi = 3.14159265f;

}  // namespace

void ctrl_loop::board_start() noexcept {
    const uint64_t now_us = t_.now_us;
    if (!s_line_cal_mbox.read(ln_cal_) || ln_cal_.magic != perception::k_line_calib_magic ||
        perception::line_calib_weak(ln_cal_) != 0u) {
        post_led_event(led_event::refused);
        (void)s_ch_ctrl.push_text(now_us, "task 3: line calib first (calib 2)");
        return;
    }
    if (!s_arm_mbox.read(arm_)) {
        post_led_event(led_event::refused);
        (void)s_ch_ctrl.push_text(now_us, "task 3: arm calib first (calib 3)");
        return;
    }
    arm_task_ = true;
    // Arm up + closed now, standing still: a servo not driven since boot goes straight to its first target (its
    // position is unknown), so that jump happens here, not at the pickup; every later move glides (~100 deg/s).
    // Turns end within 1.5 deg (0.5 deg made a 180 creep near the end and time out, 9 Dec, as in the maze 7 Dec).
    use_board_limits(true);
    post_led_event(led_event::confirm);
    core::pose g{};
    s_est.init(g, geometry::wheel_track_m, g.angle_rad - imu_.yaw_rad, 0.0f);
    s_hist.clear();
    prev_yaw_rad_ = g.angle_rad;
    localised_ = true;  // pose records to the dashboard
    trail_clear();
    ln_pos_.reset();
    ln_seq_ = 0u;
    ln_go_ = false;
    ln_narrow_ = false;
    ln_off_m_ = 0.0f;
    ln_jct_ = 0u;
    ln_next_ = 'X';
    ln_search_ = 0u;
    ln_approach_next_ = false;
    ln_turn_op_ = false;
    pick_step_ = 0u;
    half_w_m_ = k_board_half_w_m;
    depth_m_ = k_board_depth_m;
    op_i_ = 0u;
    char line[48];
    const planning::board_solution sol = planning::board_solve(k_board_test_clues);
    op_n_ = static_cast<uint8_t>(planning::board_program(sol, k_green_left, ops_, planning::k_board_ops_max));
    if (!sol.ok || op_n_ == 0u) {
        std::snprintf(line, sizeof(line), "board: %s", sol.ok ? "no program" : sol.why);
        (void)s_ch_ctrl.push_text(now_us, line);
    } else {
        std::snprintf(line, sizeof(line), "board: %s side, ours %u %u, win %u", sol.blue_side ? "blue" : "green",
                      sol.ours[0], sol.ours[1], sol.win);
        (void)s_ch_ctrl.push_text(now_us, line);
        char ops[40];
        planning::board_program_text(ops_, op_n_, ops, sizeof(ops));
        std::snprintf(line, sizeof(line), "ops: %s", ops);
        (void)s_ch_ctrl.push_text(now_us, line);
    }
    s_line_mode.store(1u);  // emitters on, reads
    enter(bench_phase::line, now_us);
    arm_move(k_lift_up);
    arm_move(k_grip_gripped);
    (void)s_ch_ctrl.push_text(now_us, "task 3: tap 2 go/stop, hold 2 end");
}

void ctrl_loop::board_end(const char* why) noexcept {
    s_line_mode.store(0u);
    motors_on(false);
    ln_go_ = false;
    arm_task_ = false;  // arm_servo_tick lets both servos go soft
    use_board_limits(false);
    localised_ = false;
    enter(bench_phase::waiting, t_.now_us);
    (void)s_ch_ctrl.push_text(t_.now_us, why);
}

void ctrl_loop::board_step(bool tapped2, bool held) noexcept {
    const uint64_t now_us = t_.now_us;
    if (held) {
        post_led_event(led_event::confirm);
        board_end("task 3 ended");
        return;
    }
    board_read_line();
    if (tapped2) {
        if (ln_go_) {
            ln_go_ = false;
            enter(bench_phase::line, now_us);  // the move stops (no moving phase)
            (void)s_ch_ctrl.push_text(now_us, "line: stopped (tap 2 = go on)");
        } else {
            ln_go_ = true;
            motors_on(true);
            board_run_op();  // the current op again (a stop inside a pickup / place: hold 2, start over)
        }
    }
    // Sweeping for the line after a turn: stop the sweep as soon as it is under the row centre.
    if (ph_ == bench_phase::line_turn && ln_search_ > 0u && ln_narrow_ && std::fabs(ln_off_m_) < k_line_found_m) {
        (void)s_ch_ctrl.push_text(now_us, "line: found again");
        board_run_op();
    }
    if (ph_ == bench_phase::pick_arm && ln_go_) pick_arm_step();
}

// The program's current op. A jct op is used up at its junction (board_junction), the others when they finish.
void ctrl_loop::board_run_op() noexcept {
    const uint64_t now_us = t_.now_us;
    if (op_i_ >= op_n_) {
        ln_go_ = false;
        enter(bench_phase::line, now_us);
        (void)s_ch_ctrl.push_text(now_us, "board: program done");
        return;
    }
    const planning::board_op& op = ops_[op_i_];
    switch (op.kind) {
        case planning::board_op_kind::jct: board_follow(ln_approach_next_ ? 'a' : 'j'); break;
        case planning::board_op_kind::dist:
            board_follow('d');
            if (ph_ == bench_phase::line_follow) s_prim.stop_after(half_w_m_);
            break;
        case planning::board_op_kind::turn:
            fresh_wheels();
            s_prim.start_turn_by(t_.pose, (op.a == 'L' ? 0.5f : -0.5f) * k_pi, k_line_turn_radps, now_us,
                                 k_line_move_timeout_us);
            ln_turn_op_ = true;
            ln_search_ = 0u;
            enter(bench_phase::line_turn, now_us);
            break;
        case planning::board_op_kind::place: place_start(); break;
        case planning::board_op_kind::end: board_follow('e'); break;
    }
}

bool ctrl_loop::board_op_needs_line() const noexcept {
    if (op_i_ >= op_n_) return false;
    const planning::board_op_kind k = ops_[op_i_].kind;
    return k == planning::board_op_kind::jct || k == planning::board_op_kind::dist ||
           k == planning::board_op_kind::end;
}

// Start a follow from where the robot stands; the line must be under the row.
void ctrl_loop::board_follow(char kind) noexcept {
    const uint64_t now_us = t_.now_us;
    if (!ln_narrow_) {
        ln_go_ = false;
        enter(bench_phase::line, now_us);
        (void)s_ch_ctrl.push_text(now_us, "line: none under the sensor");
        return;
    }
    fresh_wheels();
    const bool approach = kind == 'a';
    s_prim.start_follow_line(t_.pose, approach ? tuning::pick_approach_mps : tuning::line_follow_mps,
                             k_line_follow_max_m, now_us, k_line_follow_timeout_us);
    ln_ev_.reset(0.0f);
    ln_ev_.expect_square(approach || kind == 'e');
    ln_kind_ = kind;
    ln_approach_next_ = false;
    if (approach) (void)s_ch_ctrl.push_text(now_us, "line: approach to a piece");
    ln_next_ = 'X';
    ln_search_ = 0u;
    enter(bench_phase::line_follow, now_us);
}

// A new QTR read: the follower's line offset, and (following) junction / end events.
void ctrl_loop::board_read_line() noexcept {
    core::line_sample ls{};
    if (!s_line_mbox.read(ls) || ls.seq == ln_seq_) return;
    ln_seq_ = ls.seq;
    float norm[perception::k_line_ch];
    perception::line_normalise(ln_cal_, ls.raw_us, norm);
    bool on_line = false;
    const float pos = ln_pos_.update(norm, on_line);
    ln_narrow_ = on_line && perception::line_narrow(norm);
    ln_off_m_ = perception::line_offset_m(pos);
    if (ph_ != bench_phase::line_follow || s_prim.active_kind() != perabot::control::primitive_kind::follow_line) return;
    // Steer only on a narrow line away from events (a junction's wide reads pull the average sideways).
    s_prim.set_line(ln_off_m_, ln_narrow_ && !ln_ev_.busy());
    if (ln_next_ != 'X' || ln_kind_ == 'd') return;  // stopping already / a distance leg: no events
    const perception::line_event ev = ln_ev_.update(norm, s_prim.follow_travel_m());
    if (ev.kind == perception::line_event_kind::none) return;
    char pat[perception::k_line_ch + 1];
    perception::line_mask_text(ev.dark_mask, pat);
    char line[48];
    if (ev.kind == perception::line_event_kind::junction) {
        board_junction(ev);
        return;
    }
    const int d_mm = static_cast<int>(std::lround(ev.start_d_m * 1000.0f));
    if (ev.kind == perception::line_event_kind::square) {
        std::snprintf(line, sizeof(line), "square at %d mm m%.2f %s", d_mm, static_cast<double>(ev.mean), pat);
        (void)s_ch_ctrl.push_text(t_.now_us, line);
        ln_edge_d_ = ev.start_d_m;
        if (ln_kind_ == 'e') {  // END: the axle well inside the square
            s_prim.stop_after(ev.start_d_m + geometry::qtr_axle_forward_m + k_end_axle_in_m -
                              s_prim.follow_travel_m());
            ln_next_ = 'F';
            return;
        }
        s_prim.stop_after(0.0f);
        ln_next_ = 'P';  // then the pickup
        return;
    }
    if (ev.kind == perception::line_event_kind::area) {
        std::snprintf(line, sizeof(line), "area at %d mm %c%c %s", d_mm, ev.left ? 'L' : '-', ev.right ? 'R' : '-', pat);
    } else {
        std::snprintf(line, sizeof(line), "line lost at %d mm %s", d_mm, pat);
    }
    (void)s_ch_ctrl.push_text(t_.now_us, line);
    s_prim.stop_after(0.0f);  // brake now
    // No line on the route really ends (pieces / END are squares): white = lost (a tape gap, an angle after a turn,
    // 9 Dec after a place): sweep for it, then the same op again. A dark area: stand.
    ln_next_ = (ev.kind == perception::line_event_kind::end) ? 'Q' : 'E';
}

void ctrl_loop::board_junction(const perception::line_event& ev) noexcept {
    const uint64_t now_us = t_.now_us;
    ++ln_jct_;
    const uint8_t ways = static_cast<uint8_t>((ev.left ? 1u : 0u) + (ev.right ? 1u : 0u) + (ev.straight ? 1u : 0u));
    char act = 'X';
    // Axle on the junction centre: the QTR row saw its near edge at start_d. A follow starts on a junction centre
    // (after its turn), so this is also the leg's length.
    const float centre_d = ev.start_d_m + geometry::qtr_axle_forward_m + 0.5f * tuning::line_jct_width_m;
    if (ways == 1u) {
        act = ev.left ? 'L' : ev.right ? 'R' : 'S';
    } else if (ways > 1u && op_i_ < op_n_ && ops_[op_i_].kind == planning::board_op_kind::jct) {
        const planning::board_op& op = ops_[op_i_++];
        act = op.a;
        if (op.meas == 'w' || op.meas == 'd') {
            float& v = (op.meas == 'w') ? half_w_m_ : depth_m_;
            const float def = (op.meas == 'w') ? k_board_half_w_m : k_board_depth_m;
            const bool sane = centre_d > 0.5f * def && centre_d < 1.5f * def;
            if (sane) v = centre_d;
            char m[48];
            std::snprintf(m, sizeof(m), "board: %s %d mm%s", op.meas == 'w' ? "half width" : "depth",
                          static_cast<int>(std::lround(centre_d * 1000.0f)), sane ? "" : " (odd: kept default)");
            (void)s_ch_ctrl.push_text(now_us, m);
        }
        if (act >= 'a' && act <= 'z') {  // lowercase: that way, then an approach to a piece
            act = static_cast<char>(act - 'a' + 'A');
            ln_approach_next_ = true;
        }
        const bool there = (act == 'L' && ev.left) || (act == 'R' && ev.right) || (act == 'S' && ev.straight) ||
                           act == 'B';
        if (!there) act = 'X';
    }
    char pat[perception::k_line_ch + 1];
    perception::line_mask_text(ev.dark_mask, pat);
    const char a[2] = {act, '\0'};
    char line[48];
    std::snprintf(line, sizeof(line), "jct %u: %c%c%c -> %s %s", ln_jct_, ev.left ? 'L' : '-',
                  ev.straight ? 'S' : '-', ev.right ? 'R' : '-', act == 'X' ? "stop" : a, pat);
    (void)s_ch_ctrl.push_text(now_us, line);
    if (act == 'S') {  // drive on over it
        ln_ev_.reset(s_prim.follow_travel_m());
        if (ln_approach_next_) {
            ln_ev_.expect_square(true);
            ln_kind_ = 'a';
            ln_approach_next_ = false;
            (void)s_ch_ctrl.push_text(now_us, "line: approach (speed stays)");
        }
        return;
    }
    s_prim.stop_after(centre_d - s_prim.follow_travel_m());
    ln_next_ = (act == 'X') ? 'E' : act;  // E: stand on it (route used up / no such way)
}

void ctrl_loop::board_move_done(bool ok) noexcept {
    const uint64_t now_us = t_.now_us;
    if (!ln_go_) return;
    if (!ok) {
        ln_go_ = false;
        enter(bench_phase::line, now_us);
        (void)s_ch_ctrl.push_text(now_us, "line: move timed out (tap 2 = go)");
        return;
    }
    if (ph_ == bench_phase::pick_move) {
        pick_next();
        return;
    }
    if (ph_ == bench_phase::line_follow) {
        const char act = ln_next_;
        if (act == 'P') {  // stopped before the square: axle -> its edge = row at the edge + 88 mm - driven since
            pick_start(ln_edge_d_ + geometry::qtr_axle_forward_m - s_prim.follow_travel_m());
            return;
        }
        if (act == 'Q') {  // lost: the sweep legs (board_step stops them on the line; then the same op)
            static constexpr float k_first = 1.0f;
            fresh_wheels();
            s_prim.start_turn_by(t_.pose, k_first * k_line_search_rad, 0.5f * k_line_turn_radps, now_us,
                                 k_line_move_timeout_us);
            ln_turn_op_ = false;
            ln_search_ = 1u;
            enter(bench_phase::line_turn, now_us);
            return;
        }
        if (act == 'F') {
            ln_go_ = false;
            enter(bench_phase::line, now_us);
            (void)s_ch_ctrl.push_text(now_us, "board: in the END square, done");
            return;
        }
        if (act == 'X' && ln_kind_ == 'd') {  // at the cell edge's midpoint
            ++op_i_;
            board_run_op();
            return;
        }
        float turn = 0.0f;
        if (act == 'L') turn = 0.5f * k_pi;
        else if (act == 'R') turn = -0.5f * k_pi;
        else if (act == 'B') turn = k_pi;
        if (turn == 0.0f) {  // an end / area / stop junction / the follow ran its max: stand
            ln_go_ = false;
            enter(bench_phase::line, now_us);
            char line[48];
            std::snprintf(line, sizeof(line), "line: standing, %d mm driven",
                          static_cast<int>(std::lround(s_prim.follow_travel_m() * 1000.0f)));
            (void)s_ch_ctrl.push_text(now_us, line);
            return;
        }
        fresh_wheels();
        s_prim.start_turn_by(t_.pose, turn, k_line_turn_radps, now_us, k_line_move_timeout_us);
        ln_search_ = 0u;
        enter(bench_phase::line_turn, now_us);
        return;
    }
    // line_turn: the turn (or a sweep leg) ended. A turn op is used up; then, if the next op follows a line, the line
    // must be under the row centre (else the next sweep leg).
    if (ln_turn_op_) {
        ln_turn_op_ = false;
        ++op_i_;
        if (!board_op_needs_line()) {
            board_run_op();
            return;
        }
    }
    if (ln_narrow_ && std::fabs(ln_off_m_) < k_line_found_m) {
        board_run_op();
        return;
    }
    static constexpr float k_legs[3] = {1.0f, -2.0f, 1.0f};  // x k_line_search_rad: +20, -40, back +20
    if (ln_search_ >= 3u) {
        ln_go_ = false;
        enter(bench_phase::line, now_us);
        (void)s_ch_ctrl.push_text(now_us, "line: lost, not found by the sweep");
        return;
    }
    fresh_wheels();
    s_prim.start_turn_by(t_.pose, k_legs[ln_search_] * k_line_search_rad, 0.5f * k_line_turn_radps, now_us,
                         k_line_move_timeout_us);
    ++ln_search_;
    enter(bench_phase::line_turn, now_us);
}

// ---------------------------------------------------------------- pickup (step 2)

bool ctrl_loop::board_phase() const noexcept {
    return ph_ == bench_phase::line || ph_ == bench_phase::line_follow || ph_ == bench_phase::line_turn ||
           ph_ == bench_phase::pick_move || ph_ == bench_phase::pick_arm;
}

void ctrl_loop::pick_start(float edge_ahead_m) noexcept {
    pick_edge_m_ = edge_ahead_m;
    pick_step_ = 0u;
    char line[48];
    std::snprintf(line, sizeof(line), "pick: square edge %d mm ahead",
                  static_cast<int>(std::lround(edge_ahead_m * 1000.0f)));
    (void)s_ch_ctrl.push_text(t_.now_us, line);
    pick_next();
}

void ctrl_loop::pick_next() noexcept {
    const uint64_t now_us = t_.now_us;
    ++pick_step_;
    pick_arm_us_ = 0ull;
    switch (pick_step_) {
        case 1u:  // back off on the line it came along (known free)
            fresh_wheels();
            s_prim.start_drive_distance(t_.pose, -k_pick_backoff_m, k_pick_mps, now_us, k_line_move_timeout_us);
            enter(bench_phase::pick_move, now_us);
            break;
        case 2u:  // rear to the piece (front ~ edge + backoff + 2.5 cm away: clear of the 10.5 cm swept radius)
            fresh_wheels();
            s_prim.start_turn_by(t_.pose, k_pi, k_line_turn_radps, now_us, k_line_move_timeout_us);
            enter(bench_phase::pick_move, now_us);
            break;
        case 3u:
            (void)s_ch_ctrl.push_text(now_us, "arm 3: lift down + grip open");
            arm_move(k_lift_down);
            arm_move(k_grip_retracted);
            enter(bench_phase::pick_arm, now_us);
            break;
        case 4u: {  // piece centre = edge + half the square, behind the axle now; stop at grip depth + push
            const float back_m =
                pick_edge_m_ + k_pick_backoff_m + k_pick_square_half_m - k_pick_grip_depth_m + k_pick_push_m;
            char line[48];
            std::snprintf(line, sizeof(line), "pick: reverse %d mm", static_cast<int>(std::lround(back_m * 1000.0f)));
            (void)s_ch_ctrl.push_text(now_us, line);
            fresh_wheels();
            s_prim.start_drive_distance(t_.pose, -std::fmax(back_m, 0.005f), k_pick_mps, now_us,
                                        k_line_move_timeout_us);
            enter(bench_phase::pick_move, now_us);
            break;
        }
        case 5u:
            (void)s_ch_ctrl.push_text(now_us, "arm 5: grip close");
            arm_move(k_grip_gripped);  // fast, then hold k_pick_grip_hold_us
            enter(bench_phase::pick_arm, now_us);
            break;
        case 6u:
            (void)s_ch_ctrl.push_text(now_us, "arm 6: lift up");
            arm_move(k_lift_up);  // carry all the way up (user, 9 Dec)
            enter(bench_phase::pick_arm, now_us);
            break;
        case 7u:  // held: the program goes on (the follow back out of the branch)
            pick_step_ = 0u;
            (void)s_ch_ctrl.push_text(now_us, "pick: holding the piece");
            board_run_op();
            break;
        // ---- place (place_start): the cell is behind, facing away from the entrance
        case 11u:
        case 14u: {  // into the cell (piece centre to the cell centre), and back out to the line
            const float d = std::fmax(0.5f * depth_m_ - k_pick_grip_depth_m, 0.01f);
            if (pick_step_ == 11u) {
                char line[48];
                std::snprintf(line, sizeof(line), "place: reverse %d mm", static_cast<int>(std::lround(d * 1000.0f)));
                (void)s_ch_ctrl.push_text(now_us, line);
            }
            fresh_wheels();
            s_prim.start_drive_distance(t_.pose, pick_step_ == 11u ? -d : d, k_pick_mps, now_us,
                                        k_line_move_timeout_us);
            enter(bench_phase::pick_move, now_us);
            break;
        }
        case 12u:
            (void)s_ch_ctrl.push_text(now_us, "arm 12: lift down");
            arm_move(k_lift_down);
            enter(bench_phase::pick_arm, now_us);
            break;
        case 13u:
            (void)s_ch_ctrl.push_text(now_us, "arm 13: grip open (snap)");
            arm_snap(k_grip_retracted);  // let go at once: the piece stands
            enter(bench_phase::pick_arm, now_us);
            break;
        case 15u:  // driven clear of the piece: close the jaws, then the lift up (user, 9 Dec)
            (void)s_ch_ctrl.push_text(now_us, "arm 15: grip close");
            arm_move(k_grip_gripped);
            enter(bench_phase::pick_arm, now_us);
            break;
        case 16u:
            (void)s_ch_ctrl.push_text(now_us, "arm 16: lift up");
            arm_move(k_lift_up);
            enter(bench_phase::pick_arm, now_us);
            break;
        default:  // 17: placed
            pick_step_ = 0u;
            ++op_i_;
            (void)s_ch_ctrl.push_text(now_us, "place: done");
            board_run_op();
            break;
    }
}

void ctrl_loop::place_start() noexcept {
    pick_step_ = 10u;
    pick_next();
}

// Wait for both servos to glide to their targets, then k_arm_seq_dwell_us more (the horn settles).
void ctrl_loop::pick_arm_step() noexcept {
    if (!arm_at_target()) return;
    if (pick_arm_us_ == 0ull) pick_arm_us_ = t_.now_us;
    // The pulses reach the target here; the servos have no feedback, so hold on (longer after a grip move).
    const bool grip_moved = pick_step_ == 3u || pick_step_ == 5u || pick_step_ == 15u;
    const uint64_t hold_us = (pick_step_ == 13u) ? k_place_open_hold_us
                             : grip_moved        ? k_pick_grip_hold_us
                                                 : k_pick_lift_hold_us;
    if (t_.now_us - pick_arm_us_ >= hold_us) {
        char line[48];
        std::snprintf(line, sizeof(line), "arm %u done (%u ms)", pick_step_,
                      static_cast<unsigned>((t_.now_us - phase_start_us_) / 1000ull));
        (void)s_ch_ctrl.push_text(t_.now_us, line);
        pick_next();
    }
}

}  // namespace perabot::app
