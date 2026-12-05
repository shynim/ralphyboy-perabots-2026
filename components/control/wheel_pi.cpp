#include "wheel_pi.h"

#include <cmath>

#include "units.h"

namespace perabot::control {

namespace {

int sign_of(float x, float eps = 1e-4f) noexcept {
    if (x > eps) {
        return 1;
    }
    if (x < -eps) {
        return -1;
    }
    return 0;
}

}  // namespace

void wheel_pi::set_gains(const wheel_pi_gains& gains) noexcept {
    gains_ = gains;
    if (gains_.max_volts <= 0.0f) {
        gains_.max_volts = 6.0f;
    }
    if (gains_.max_integrator_volts < 0.0f) {
        gains_.max_integrator_volts = 0.0f;
    }
    if (gains_.reverse_freeze_s < 0.0f) {
        gains_.reverse_freeze_s = 0.0f;
    }
}

void wheel_pi::reset() noexcept {
    prev_target_mps_ = 0.0f;
    integrator_v_ = 0.0f;
    freeze_timer_s_ = 0.0f;
    target_pos_m_ = 0.0f;
    pos_error_m_ = 0.0f;
    has_pos_ref_ = false;
}

float wheel_pi::step(float target_speed_mps,
                     float measured_speed_mps,
                     float measured_pos_m,
                     float dt_s) noexcept {
    if (dt_s <= 0.0f || !std::isfinite(dt_s)) {
        return 0.0f;
    }

    const float tgt = std::isfinite(target_speed_mps) ? target_speed_mps : 0.0f;
    const float meas = std::isfinite(measured_speed_mps) ? measured_speed_mps : 0.0f;
    const float pos = std::isfinite(measured_pos_m) ? measured_pos_m : target_pos_m_;
    if (!has_pos_ref_) {
        target_pos_m_ = pos;
        has_pos_ref_ = true;
    }

    const int prev_dir = sign_of(prev_target_mps_);
    const int new_dir = sign_of(tgt);
    if (prev_dir != 0 && new_dir != 0 && prev_dir != new_dir) {
        freeze_timer_s_ = gains_.reverse_freeze_s;
        integrator_v_ = 0.0f;
        pos_error_m_ = 0.0f;
    }

    if (freeze_timer_s_ > 0.0f) {
        freeze_timer_s_ -= dt_s;
        if (freeze_timer_s_ < 0.0f) {
            freeze_timer_s_ = 0.0f;
        }
        prev_target_mps_ = tgt;
        target_pos_m_ = pos;  // restart the position target from where the wheel stopped
        return 0.0f;
    }

    const float accel_mps2 = (tgt - prev_target_mps_) / dt_s;
    prev_target_mps_ = tgt;

    float ff_volts = gains_.kv_v_per_mps * tgt + gains_.ka_v_per_mps2 * accel_mps2;
    const int dir = sign_of(tgt);
    if (dir != 0) {
        ff_volts += static_cast<float>(dir) * gains_.ks_v;
    }

    const float err = tgt - meas;
    const float p_volts = gains_.kp * err;

    // Position term. The target is held within max_integrator_volts / ki of the wheel (anti-windup): a stalled
    // wheel drags its target along instead of storing distance to lurch through later.
    target_pos_m_ += tgt * dt_s;
    float pos_err = target_pos_m_ - pos;
    if (gains_.ki > 0.0f) {
        const float lim_m = gains_.max_integrator_volts / gains_.ki;
        if (pos_err > lim_m) {
            pos_err = lim_m;
        } else if (pos_err < -lim_m) {
            pos_err = -lim_m;
        }
    } else {
        pos_err = 0.0f;
    }
    target_pos_m_ = pos + pos_err;
    pos_error_m_ = pos_err;
    integrator_v_ = gains_.ki * pos_err;

    const float total_volts = ff_volts + p_volts + integrator_v_;
    return core::clamp_float(total_volts, -gains_.max_volts, gains_.max_volts);
}

}  // namespace perabot::control
