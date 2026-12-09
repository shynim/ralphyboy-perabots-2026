// Calibration 3, the arm (MG90S grip + lift). The only code that pulses the servos. Entered with button 1 (index 1
// yellow); hold button 2 = end. Positions start from NVS, else tuning::servo_*_us.
// Force (user, 9 Dec): the servos get pulses only here, in set and test, and in Task 3 (ctrl_trial3.cpp) (both held: a soft lift drops the arm onto
// the jaws). Everywhere else they are soft (no pulses), enforced every tick by arm_servo_tick(); the choose step too.
// Motion: every move glides at k_servo_slew_us_per_s from the last pulse sent (a servo never driven since boot goes
// straight to its first target: its position is unknown). Each kept position is saved to NVS at once.
//   choose (on entry, both soft): tap 2 = set / test (index 1 yellow / green), tap 1 = start it.
//   1 set positions: the 5 positions in turn (grip retracted, gripped; lift down, neutral, up), that servo moves
//     there (the lift holds neutral while the grip is set, the grip its kept retracted value while the lift is set): tap 1 = -30 us, tap 2 = +30 us, hold 1 = keep it, next. After the 5th: all saved
//     to NVS, back to choose (test picked). An end position past the mechanism's stop makes the servo push on it
//     (hum, heat): set it just short of the stop.
//   2 test (both held, from rest): tap 1 = the next position, tap 2 = a pick-and-place sequence (each move done +
//     0.4 s),
//     hold 1 = back to choose.
#include "ctrl.h"

namespace perabot::app {

namespace {
struct servo_pose {
    const char* name;
    bool lift;
};
// Lift down -> neutral -> up runs one way, so there is little tapping between them.
constexpr servo_pose k_poses[k_servo_poses] = {{"grip RETRACTED", false}, {"grip GRIPPED", false},
                                               {"lift DOWN", true}, {"lift NEUTRAL", true}, {"lift UP", true}};
// Test sequence: rest, down, grip, up, down, release, rest.
constexpr uint8_t k_seq[] = {k_grip_retracted, k_lift_neutral, k_lift_down, k_grip_gripped,
                             k_lift_up,        k_lift_down,    k_grip_retracted, k_lift_neutral};
constexpr uint8_t k_seq_len = sizeof(k_seq);

constexpr uint32_t k_led_dim = 40u;

void pulse(bool lift, uint16_t us) {
    if (us < k_servo_min_us || us > k_servo_max_us) return;  // a bad NVS value never reaches the servo
    hal::EspPwmOutput& out = lift ? s_servo_lift : s_servo_grip;
    (void)out.set_duty(static_cast<float>(us) * 1e-6f * static_cast<float>(pins::servo_pwm_freq_hz));
}

// 90 deg = 1500 us, ~10 us per degree (nominal: the microseconds are the real value).
int nominal_deg(uint16_t us) { return 90 + (static_cast<int>(us) - 1500) / 10; }

arm_positions arm_defaults() {
    arm_positions a{};
    a.us[k_grip_retracted] = tuning::servo_grip_retracted_us;
    a.us[k_grip_gripped] = tuning::servo_grip_gripped_us;
    a.us[k_lift_down] = tuning::servo_lift_down_us;
    a.us[k_lift_neutral] = tuning::servo_lift_neutral_us;
    a.us[k_lift_up] = tuning::servo_lift_up_us;
    return a;
}
}  // namespace

// Sets the target; arm_servo_tick glides there.
void ctrl_loop::arm_move(uint8_t pose) noexcept {
    const int i = k_poses[pose].lift ? 1 : 0;
    const uint16_t us = arm_.us[pose];
    if (us < k_servo_min_us || us > k_servo_max_us) return;  // a bad NVS value never reaches the servo
    servo_tgt_us_[i] = us;
    if (servo_cur_us_[i] == 0.0f) servo_cur_us_[i] = static_cast<float>(us);  // first drive since boot: go there
    if (!servo_on_[i]) pulse(i == 1, static_cast<uint16_t>(std::lround(servo_cur_us_[i])));  // wake: hold, then glide
    servo_on_[i] = true;
}

void ctrl_loop::arm_snap(uint8_t pose) noexcept {
    const int i = k_poses[pose].lift ? 1 : 0;
    const uint16_t us = arm_.us[pose];
    if (us < k_servo_min_us || us > k_servo_max_us) return;
    servo_tgt_us_[i] = us;
    servo_cur_us_[i] = static_cast<float>(us);
    pulse(i == 1, us);
    servo_on_[i] = true;
}

bool ctrl_loop::arm_at_target() const noexcept {
    for (int i = 0; i < 2; ++i) {
        if (servo_on_[i] && servo_cur_us_[i] != static_cast<float>(servo_tgt_us_[i])) return false;
    }
    return true;
}

void ctrl_loop::arm_start() noexcept {
    if (!s_arm_mbox.read(arm_)) arm_ = arm_defaults();  // calib_start has entered the calib phase
    (void)s_ch_ctrl.push_text(t_.now_us, "arm calib: tap 2 = set/test, tap 1 = go");
    arm_pick_ = 1u;
    arm_mode(0u);
}

// Pulses off (output held low): the servo goes limp. servo_cur_us_ is kept: the next drive glides from there.
void ctrl_loop::servo_soft(bool lift) noexcept {
    (void)(lift ? s_servo_lift : s_servo_grip).set_duty(0.0f);
    servo_on_[lift ? 1 : 0] = false;
}

void ctrl_loop::servo_release() noexcept {
    servo_soft(false);
    servo_soft(true);
}

// Called every CTRL tick: only the arm calibration's set / test and Task 3 (holding a piece, user 9 Dec) may leave
// pulses on; driven servos glide.
void ctrl_loop::arm_servo_tick() noexcept {
    const bool arm_live = (ph_ == bench_phase::calib && calib_sel_ == 3u && arm_mode_ != 0u) || (arm_task_ && board_phase());
    if (!arm_live) {
        if (servo_on_[0] || servo_on_[1]) servo_release();
        return;
    }
    const float step = (arm_task_ && board_phase() ? k_servo_slew_task_us_per_s : k_servo_slew_us_per_s) * t_.dt_s;
    const float grip_step = k_grip_close_us_per_s * t_.dt_s;
    for (int i = 0; i < 2; ++i) {
        if (!servo_on_[i]) continue;
        const float tgt = static_cast<float>(servo_tgt_us_[i]);
        float& cur = servo_cur_us_[i];
        if (cur == tgt) continue;
        const float st = (i == 0 && arm_task_ && board_phase()) ? grip_step : step;  // Task 3: the grip is fast
        cur = (cur < tgt) ? std::fmin(cur + st, tgt) : std::fmax(cur - st, tgt);
        pulse(i == 1, static_cast<uint16_t>(std::lround(cur)));
    }
}

void ctrl_loop::arm_mode(uint8_t mode) noexcept {
    arm_mode_ = mode;
    arm_pose_ = 0u;
    arm_seq_ = 0u;
    if (mode == 0u) {  // choose: both soft, index 1 = the pick
        servo_release();
        s_calib_led.store(arm_pick_ == 1u ? 0u : (k_led_dim << 8));
        (void)s_ch_ctrl.push_text(t_.now_us, arm_pick_ == 1u ? "arm: SET picked (tap 1 = go, tap 2 = test)"
                                                             : "arm: TEST picked (tap 1 = go, tap 2 = set)");
    } else if (mode == 1u) {
        s_calib_led.store(0u);  // index 1 yellow: setting
        (void)s_ch_ctrl.push_text(t_.now_us, "arm 1: set: tap 1 -, tap 2 +, hold 1 = keep");
        arm_move(k_lift_neutral);  // hold the arm up while the grip is set
        arm_move(arm_pose_);
        arm_prompt();
    } else {
        s_calib_led.store(k_led_dim << 8);  // index 1 green: test
        arm_pose_ = k_servo_poses - 1u;     // the first tap 1 goes to position 1
        arm_move(k_grip_retracted);         // both held from rest (lift up blocks the LiDAR)
        arm_move(k_lift_neutral);
        (void)s_ch_ctrl.push_text(t_.now_us, "arm 2: test: tap 1 next, tap 2 seq, hold 1 back");
    }
}

void ctrl_loop::arm_prompt() noexcept {
    char line[48];
    const uint16_t us = arm_.us[arm_pose_];
    std::snprintf(line, sizeof(line), "%u/%u %s: %u us (~%d deg)", arm_pose_ + 1u, k_servo_poses,
                  k_poses[arm_pose_].name, us, nominal_deg(us));
    (void)s_ch_ctrl.push_text(t_.now_us, line);
}

void ctrl_loop::arm_step(bool tapped1, bool tapped2, bool held1) noexcept {
    const uint64_t now_us = t_.now_us;
    char line[48];
    if (arm_mode_ == 0u) {
        if (tapped2) {
            arm_pick_ = (arm_pick_ == 1u) ? 2u : 1u;
            arm_mode(0u);
        } else if (tapped1) {
            arm_mode(arm_pick_);
        }
        return;
    }
    if (arm_mode_ == 1u) {
        if (held1) {  // keep this one (saved at once), next; after the last: back to choose
            post_led_event(led_event::calib_confirm);
            s_arm_mbox.write(arm_);
            s_arm_save_req.fetch_add(1u);
            if (arm_pose_ + 1u < k_servo_poses) {
                ++arm_pose_;
                if (k_poses[arm_pose_].lift && !k_poses[arm_pose_ - 1u].lift) arm_move(k_grip_retracted);  // grip holds
                arm_move(arm_pose_);
                arm_prompt();
                return;
            }
            std::snprintf(line, sizeof(line), "grip us: retracted %u gripped %u", arm_.us[k_grip_retracted],
                          arm_.us[k_grip_gripped]);
            (void)s_ch_ctrl.push_text(now_us, line);
            std::snprintf(line, sizeof(line), "lift us: down %u neutral %u up %u", arm_.us[k_lift_down],
                          arm_.us[k_lift_neutral], arm_.us[k_lift_up]);
            (void)s_ch_ctrl.push_text(now_us, line);
            arm_pick_ = 2u;
            arm_mode(0u);
            return;
        }
        if (tapped1 == tapped2) return;  // none (or both at once)
        uint16_t& us = arm_.us[arm_pose_];
        const int next = static_cast<int>(us) + (tapped2 ? k_servo_step_us : -k_servo_step_us);
        if (next < k_servo_min_us || next > k_servo_max_us) {
            post_led_event(led_event::calib_refused);
            return;
        }
        us = static_cast<uint16_t>(next);
        arm_move(arm_pose_);
        arm_prompt();
        return;
    }

    // Mode 2, test.
    if (held1) {
        arm_pick_ = 2u;
        arm_mode(0u);
        return;
    }
    if (tapped1) {
        arm_seq_ = 0u;
        arm_pose_ = static_cast<uint8_t>((arm_pose_ + 1u) % k_servo_poses);
        arm_move(arm_pose_);
        arm_prompt();
    }
    if (tapped2) {
        arm_seq_ = 1u;
        arm_seq_us_ = now_us;
        arm_move(k_seq[0]);
        (void)s_ch_ctrl.push_text(now_us, "arm: sequence (rest down grip up down open)");
    }
    if (arm_seq_ != 0u) {  // the next move once this one is done and held k_arm_seq_dwell_us
        if (!arm_at_target()) {
            arm_seq_us_ = now_us;
            return;
        }
        if (now_us - arm_seq_us_ < k_arm_seq_dwell_us) return;
        if (arm_seq_ >= k_seq_len) {
            arm_seq_ = 0u;
            (void)s_ch_ctrl.push_text(now_us, "arm: sequence done");
            return;
        }
        arm_move(k_seq[arm_seq_]);
        arm_seq_us_ = now_us;
        ++arm_seq_;
    }
}

}  // namespace perabot::app
