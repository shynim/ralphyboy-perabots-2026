// Arm servo setup, not reachable (see main/README.md). The only code that pulses the servos.
//   centre: both at 90 deg and holding, to fit the horns with the mechanisms about half way. Hold button 2 = go on.
//   jog:    one position at a time: button 1 tap = shorter pulse, button 2 tap = longer, hold button 2 = save.
// After the last position a hold ends the task and the pulses stop. ABORT stops them at once.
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

void pulse(bool lift, uint16_t us) {
    hal::EspPwmOutput& out = lift ? s_servo_lift : s_servo_grip;
    (void)out.set_duty(static_cast<float>(us) * 1e-6f * static_cast<float>(pins::servo_pwm_freq_hz));
}

// 90 deg = 1500 us, ~10 us per degree (nominal: the microseconds are the real value).
int nominal_deg(uint16_t us) { return 90 + (static_cast<int>(us) - 1500) / 10; }
}  // namespace

void ctrl_loop::servo_start() noexcept {
    servo_step_ = 0u;
    servo_grip_us_ = k_servo_centre_us;
    servo_lift_us_ = k_servo_centre_us;
    pulse(false, servo_grip_us_);
    pulse(true, servo_lift_us_);
    enter(bench_phase::servo, t_.now_us);
    (void)s_ch_ctrl.push_text(t_.now_us, "servo: both at 90, fit horns. hold 2 = jog");
}

// Pulses off: the servos go limp.
void ctrl_loop::servo_release() noexcept {
    (void)s_servo_grip.set_duty(0.0f);
    (void)s_servo_lift.set_duty(0.0f);
}

void ctrl_loop::servo_prompt() noexcept {
    char line[48];
    const servo_pose& p = k_poses[servo_step_ - 1u];
    std::snprintf(line, sizeof(line), "set %s: tap 1/2, hold 2 = save", p.name);
    (void)s_ch_ctrl.push_text(t_.now_us, line);
}

void ctrl_loop::servo_step(bool minus, bool plus, bool held) noexcept {
    char line[48];
    if (held) {
        post_led_event(led_event::confirm);
        if (servo_step_ >= 1u && servo_step_ <= k_servo_poses) {
            const servo_pose& p = k_poses[servo_step_ - 1u];
            const uint16_t us = p.lift ? servo_lift_us_ : servo_grip_us_;
            servo_saved_us_[servo_step_ - 1u] = us;
            std::snprintf(line, sizeof(line), "SAVED %s = %u us", p.name, us);
            (void)s_ch_ctrl.push_text(t_.now_us, line);
        }
        if (servo_step_ > k_servo_poses) {
            servo_release();
            enter(bench_phase::waiting, t_.now_us);
            (void)s_ch_ctrl.push_text(t_.now_us, "servo setup ended: pulses off");
            return;
        }
        ++servo_step_;
        if (servo_step_ <= k_servo_poses) {
            servo_prompt();
        } else {
            std::snprintf(line, sizeof(line), "grip us: retracted %u gripped %u", servo_saved_us_[0],
                          servo_saved_us_[1]);
            (void)s_ch_ctrl.push_text(t_.now_us, line);
            std::snprintf(line, sizeof(line), "lift us: down %u neutral %u up %u", servo_saved_us_[2],
                          servo_saved_us_[3], servo_saved_us_[4]);
            (void)s_ch_ctrl.push_text(t_.now_us, line);
            (void)s_ch_ctrl.push_text(t_.now_us, "hold 2 = end");
        }
        return;
    }
    if (servo_step_ == 0u || servo_step_ > k_servo_poses || minus == plus) return;
    const servo_pose& p = k_poses[servo_step_ - 1u];
    uint16_t& us = p.lift ? servo_lift_us_ : servo_grip_us_;
    const int next = static_cast<int>(us) + (plus ? k_servo_step_us : -k_servo_step_us);
    if (next < k_servo_min_us || next > k_servo_max_us) {
        post_led_event(led_event::refused);
        return;
    }
    us = static_cast<uint16_t>(next);
    pulse(p.lift, us);
    std::snprintf(line, sizeof(line), "%s: %u us (~%d deg)", p.name, us, nominal_deg(us));
    (void)s_ch_ctrl.push_text(t_.now_us, line);
}

}  // namespace perabot::app
