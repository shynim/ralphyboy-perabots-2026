#include "motors.h"

#include <cmath>

#include "tuning.h"
#include "units.h"

namespace perabot::drivers {

namespace {

float slew_toward(float current, float target, float max_step) noexcept {
    if (max_step <= 0.0f) {
        return target;
    }
    const float diff = target - current;
    if (diff > max_step) {
        return current + max_step;
    }
    if (diff < -max_step) {
        return current - max_step;
    }
    return target;
}

}  // namespace

bool motor_driver::init(pwm_output* left_pwm,
                        pwm_output* right_pwm,
                        core::mailbox<core::dir_request>* dir_req_out,
                        core::mailbox<core::dir_applied>* dir_applied_in) noexcept {
    if (left_pwm == nullptr || right_pwm == nullptr) {
        state_ = core::health_state::health_failed;
        return false;
    }
    left_pwm_ = left_pwm;
    right_pwm_ = right_pwm;
    dir_req_out_ = dir_req_out;
    dir_applied_in_ = dir_applied_in;

    rail_voltage_v_ = config::tuning::motor_rail_volts;
    reverse_threshold_v_ = config::tuning::motor_reverse_volts;
    current_left_duty_ = 0.0f;
    current_right_duty_ = 0.0f;
    applied_left_dir_ = core::dir_state::dir_coast;
    applied_right_dir_ = core::dir_state::dir_coast;
    pending_left_dir_ = core::dir_state::dir_coast;
    pending_right_dir_ = core::dir_state::dir_coast;
    awaiting_left_dir_ = false;
    awaiting_right_dir_ = false;
    next_req_id_ = 1u;
    active_req_id_ = 0u;
    req_issued_us_ = 0ULL;

    (void)left_pwm_->set_duty(0.0f);
    (void)right_pwm_->set_duty(0.0f);
    state_ = core::health_state::health_ok;
    return true;
}

void motor_driver::set_rail_voltage(float rail_v) noexcept {
    if (rail_v > 0.5f) {
        rail_voltage_v_ = rail_v;
    }
}

void motor_driver::set_deadband(float left_duty, float right_duty) noexcept {
    deadband_left_ = core::clamp_float(left_duty, 0.0f, 0.5f);
    deadband_right_ = core::clamp_float(right_duty, 0.0f, 0.5f);
}

void motor_driver::set_slew_limit(float max_duty_per_sec) noexcept {
    if (max_duty_per_sec > 0.0f) {
        max_duty_slew_per_s_ = max_duty_per_sec;
    }
}

void motor_driver::set_reverse_threshold(float volts) noexcept {
    if (volts >= 0.0f) {
        reverse_threshold_v_ = volts;
    }
}

namespace {

float dir_sign(core::dir_state d) noexcept {
    if (d == core::dir_state::dir_fwd) {
        return 1.0f;
    }
    if (d == core::dir_state::dir_rev) {
        return -1.0f;
    }
    return 0.0f;
}

core::dir_state opposite(core::dir_state d) noexcept {
    return (d == core::dir_state::dir_fwd) ? core::dir_state::dir_rev : core::dir_state::dir_fwd;
}

}  // namespace

// A reversal costs an I2C handshake and one CTRL tick at 0 V, so small opposite commands (controller noise around
// zero) do not reverse: only a target the other way, or a strong opposite push (active braking), does.
core::dir_state motor_driver::desired_dir_from_cmd(float speed_cmd,
                                                   float volts_cmd,
                                                   core::dir_state current_dir) const noexcept {
    const float cur = dir_sign(current_dir);
    if (cur == 0.0f) {  // coast / brake: start in the commanded direction
        const float mag = (std::fabs(volts_cmd) > k_dir_reversal_threshold) ? volts_cmd : speed_cmd;
        if (mag > 1e-4f) {
            return core::dir_state::dir_fwd;
        }
        if (mag < -1e-4f) {
            return core::dir_state::dir_rev;
        }
        return current_dir;
    }
    const float volts_along = volts_cmd * cur;
    const float speed_along = speed_cmd * cur;
    if (volts_along < -reverse_threshold_v_) {
        return opposite(current_dir);
    }
    if (speed_along < -1e-4f && volts_along <= 0.0f) {
        return opposite(current_dir);
    }
    return current_dir;
}

motor_step_output motor_driver::apply_wheel_targets(const core::wheel_target& target,
                                                    float left_volts_cmd,
                                                    float right_volts_cmd,
                                                    float dt_s,
                                                    uint64_t now_us,
                                                    bool freeze_left_integrator,
                                                    bool freeze_right_integrator) noexcept {
    motor_step_output out{};
    if (left_pwm_ == nullptr || right_pwm_ == nullptr) {
        safe();
        out.dir_timeout_fault = true;
        return out;
    }

    if (dir_applied_in_ != nullptr) {
        core::dir_applied applied{};
        if (dir_applied_in_->read(applied) && applied.req_id == active_req_id_ && active_req_id_ != 0u) {
            if (!applied.ok) {
                error_count_ += 1u;
                state_ = core::health_state::health_failed;
                safe();
                out.dir_timeout_fault = true;
                return out;
            }
            if (awaiting_left_dir_) {
                applied_left_dir_ = applied.left_dir;
                awaiting_left_dir_ = false;
            }
            if (awaiting_right_dir_) {
                applied_right_dir_ = applied.right_dir;
                awaiting_right_dir_ = false;
            }
        }
    }

    if ((awaiting_left_dir_ || awaiting_right_dir_) &&
        now_us >= req_issued_us_ &&
        (now_us - req_issued_us_) > k_dir_handshake_timeout_us) {
        error_count_ += 1u;
        state_ = core::health_state::health_failed;
        safe();
        out.dir_timeout_fault = true;
        return out;
    }

    const core::dir_state want_l = desired_dir_from_cmd(
        target.left_speed_mps, left_volts_cmd, applied_left_dir_);
    const core::dir_state want_r = desired_dir_from_cmd(
        target.right_speed_mps, right_volts_cmd, applied_right_dir_);

    bool need_new_req = false;
    if (want_l != applied_left_dir_ && (!awaiting_left_dir_ || pending_left_dir_ != want_l)) {
        awaiting_left_dir_ = true;
        pending_left_dir_ = want_l;
        need_new_req = true;
    }
    if (want_r != applied_right_dir_ && (!awaiting_right_dir_ || pending_right_dir_ != want_r)) {
        awaiting_right_dir_ = true;
        pending_right_dir_ = want_r;
        need_new_req = true;
    }

    if (need_new_req && dir_req_out_ != nullptr) {
        core::dir_request req{};
        req.req_id = next_req_id_++;
        if (next_req_id_ == 0u) {
            next_req_id_ = 1u;
        }
        req.issue_time_us = now_us;
        req.left_dir = awaiting_left_dir_ ? pending_left_dir_ : applied_left_dir_;
        req.right_dir = awaiting_right_dir_ ? pending_right_dir_ : applied_right_dir_;
        active_req_id_ = req.req_id;
        req_issued_us_ = now_us;
        dir_req_out_->write(req);
    }

    const float safe_dt = (dt_s > 0.0f && dt_s < 0.2f) ? dt_s : 0.005f;
    const float max_step = max_duty_slew_per_s_ * safe_dt;

    // Volts along the applied direction; an opposite command too small to reverse gives 0 V.
    float raw_duty_l = core::clamp_float(left_volts_cmd * dir_sign(applied_left_dir_) / rail_voltage_v_, 0.0f, 1.0f);
    float raw_duty_r = core::clamp_float(right_volts_cmd * dir_sign(applied_right_dir_) / rail_voltage_v_, 0.0f, 1.0f);

    if (raw_duty_l > 0.001f && raw_duty_l < deadband_left_) {
        raw_duty_l = deadband_left_;
    }
    if (raw_duty_r > 0.001f && raw_duty_r < deadband_right_) {
        raw_duty_r = deadband_right_;
    }

    if (awaiting_left_dir_ || freeze_left_integrator || std::fabs(target.left_speed_mps) < 1e-4f) {
        current_left_duty_ = 0.0f;
    } else {
        current_left_duty_ = slew_toward(current_left_duty_, raw_duty_l, max_step);
    }

    if (awaiting_right_dir_ || freeze_right_integrator || std::fabs(target.right_speed_mps) < 1e-4f) {
        current_right_duty_ = 0.0f;
    } else {
        current_right_duty_ = slew_toward(current_right_duty_, raw_duty_r, max_step);
    }

    (void)left_pwm_->set_duty(current_left_duty_);
    (void)right_pwm_->set_duty(current_right_duty_);

    last_update_us_ = now_us;
    out.left_duty01 = current_left_duty_;
    out.right_duty01 = current_right_duty_;
    out.dir_pending_left = awaiting_left_dir_;
    out.dir_pending_right = awaiting_right_dir_;
    out.dir_timeout_fault = false;
    return out;
}

void motor_driver::step(uint64_t now_us) noexcept {
    if (left_pwm_ == nullptr || right_pwm_ == nullptr) {
        state_ = core::health_state::health_failed;
        return;
    }
    if ((awaiting_left_dir_ || awaiting_right_dir_) &&
        now_us >= req_issued_us_ &&
        (now_us - req_issued_us_) > k_dir_handshake_timeout_us) {
        error_count_ += 1u;
        state_ = core::health_state::health_failed;
        safe();
    }
}

core::health_report motor_driver::health() const noexcept {
    core::health_report rep{};
    rep.dev_id = core::device_id::dev_motors;
    rep.state = state_;
    rep.last_sample_us = last_update_us_;
    rep.error_count = error_count_;
    rep.drop_count = drop_count_;
    return rep;
}

void motor_driver::safe() noexcept {
    current_left_duty_ = 0.0f;
    current_right_duty_ = 0.0f;
    awaiting_left_dir_ = false;
    awaiting_right_dir_ = false;
    if (left_pwm_ != nullptr) {
        (void)left_pwm_->set_duty(0.0f);
        left_pwm_->force_low_immediate();
    }
    if (right_pwm_ != nullptr) {
        (void)right_pwm_->set_duty(0.0f);
        right_pwm_->force_low_immediate();
    }
}

}  // namespace perabot::drivers
