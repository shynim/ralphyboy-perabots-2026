#include "trapezoid_profile.h"

#include <cmath>

namespace perabot::control {

void trapezoid_profile::start(float distance, float max_speed, float accel) noexcept {
    sign_ = (distance < 0.0f) ? -1.0f : 1.0f;
    dist_ = std::fabs(distance);
    accel_ = (accel > 1e-6f) ? accel : 1.0f;
    v_peak_ = (max_speed > 1e-6f) ? max_speed : 0.1f;
    t_acc_s_ = v_peak_ / accel_;
    d_acc_ = 0.5f * accel_ * t_acc_s_ * t_acc_s_;
    if (2.0f * d_acc_ > dist_) {  // triangle: never reaches max_speed
        v_peak_ = std::sqrt(accel_ * dist_);
        t_acc_s_ = v_peak_ / accel_;
        d_acc_ = 0.5f * dist_;
    }
    t_cruise_s_ = (v_peak_ > 1e-6f) ? (dist_ - 2.0f * d_acc_) / v_peak_ : 0.0f;
    t_end_s_ = 2.0f * t_acc_s_ + t_cruise_s_;
}

profile_point trapezoid_profile::at(float t_s) const noexcept {
    profile_point p{0.0f, 0.0f, 0.0f, false};
    if (dist_ <= 0.0f || t_s >= t_end_s_) {
        p.pos = sign_ * dist_;
        p.finished = true;
        return p;
    }
    if (t_s <= 0.0f) {
        return p;
    }
    if (t_s < t_acc_s_) {
        p.pos = 0.5f * accel_ * t_s * t_s;
        p.speed = accel_ * t_s;
        p.accel = accel_;
    } else if (t_s < t_acc_s_ + t_cruise_s_) {
        p.pos = d_acc_ + v_peak_ * (t_s - t_acc_s_);
        p.speed = v_peak_;
    } else {
        const float tr = t_end_s_ - t_s;
        p.pos = dist_ - 0.5f * accel_ * tr * tr;
        p.speed = accel_ * tr;
        p.accel = -accel_;
    }
    p.pos *= sign_;
    p.speed *= sign_;
    p.accel *= sign_;
    return p;
}

}  // namespace perabot::control
