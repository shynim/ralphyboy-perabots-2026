#include "encoders.h"

#include "geometry.h"
#include "tuning.h"
#include "units.h"

namespace perabot::drivers {

bool encoders_driver::init(pulse_counter* left_pcnt,
                           pulse_counter* right_pcnt,
                           core::mailbox<core::wheel_sample>* out_mailbox) noexcept {
    if (left_pcnt == nullptr || right_pcnt == nullptr) {
        state_ = core::health_state::health_failed;
        return false;
    }
    left_pcnt_ = left_pcnt;
    right_pcnt_ = right_pcnt;
    out_mailbox_ = out_mailbox;

    set_wheel_diameters(config::geometry::wheel_diameter_left_m, config::geometry::wheel_diameter_right_m);
    track_m_ = config::geometry::wheel_track_m;
    cpr_l_ = static_cast<float>(config::geometry::encoder_cpr_left);
    cpr_r_ = static_cast<float>(config::geometry::encoder_cpr_right);
    set_count_signs(config::geometry::encoder_sign_left, config::geometry::encoder_sign_right);
    set_speed_window(config::tuning::encoder_speed_window_ticks);

    has_prev_ = false;
    prev_time_us_ = 0ULL;
    prev_count_l_ = 0;
    prev_count_r_ = 0;
    hist_count_ = 0u;
    hist_idx_ = 0u;
    seq_ = 0u;
    latest_ = core::wheel_sample{};
    state_ = core::health_state::health_ok;
    return true;
}

void encoders_driver::set_geometry(float wheel_diameter_m,
                                   float track_m,
                                   float counts_per_rev_l,
                                   float counts_per_rev_r) noexcept {
    set_wheel_diameters(wheel_diameter_m, wheel_diameter_m);
    if (track_m > 0.01f) {
        track_m_ = track_m;
    }
    if (counts_per_rev_l > 1.0f) {
        cpr_l_ = counts_per_rev_l;
    }
    if (counts_per_rev_r > 1.0f) {
        cpr_r_ = counts_per_rev_r;
    }
}

void encoders_driver::set_wheel_diameters(float left_m, float right_m) noexcept {
    if (left_m > 0.005f) {
        wheel_diameter_l_m_ = left_m;
    }
    if (right_m > 0.005f) {
        wheel_diameter_r_m_ = right_m;
    }
}

void encoders_driver::set_count_signs(int8_t sign_l, int8_t sign_r) noexcept {
    sign_l_ = (sign_l < 0) ? -1 : 1;
    sign_r_ = (sign_r < 0) ? -1 : 1;
}

void encoders_driver::set_speed_window(size_t n) noexcept {
    speed_window_ = (n < 1u) ? 1u : (n > k_speed_avg_window) ? k_speed_avg_window : n;
}

core::wheel_sample encoders_driver::step(uint64_t now_us) noexcept {
    if (left_pcnt_ == nullptr || right_pcnt_ == nullptr) {
        state_ = core::health_state::health_failed;
        return latest_;
    }

    const int64_t cnt_l = sign_l_ * left_pcnt_->read_accumulated_count();
    const int64_t cnt_r = sign_r_ * right_pcnt_->read_accumulated_count();

    core::wheel_sample sample{};
    sample.timestamp_us = now_us;
    sample.seq = ++seq_;
    sample.left_count = static_cast<int32_t>(cnt_l);
    sample.right_count = static_cast<int32_t>(cnt_r);

    if (!has_prev_ || now_us <= prev_time_us_) {
        has_prev_ = true;
        prev_time_us_ = now_us;
        prev_count_l_ = cnt_l;
        prev_count_r_ = cnt_r;
        sample.left_speed_mps = 0.0f;
        sample.right_speed_mps = 0.0f;
        sample.status = core::sample_status::ok;
        latest_ = sample;
        if (out_mailbox_ != nullptr) {
            out_mailbox_->write(latest_);
        }
        return latest_;
    }

    const float dt_s = static_cast<float>(now_us - prev_time_us_) * 1e-6f;
    const int64_t dl = cnt_l - prev_count_l_;
    const int64_t dr = cnt_r - prev_count_r_;

    prev_time_us_ = now_us;
    prev_count_l_ = cnt_l;
    prev_count_r_ = cnt_r;

    hist_dl_[hist_idx_] = dl;
    hist_dr_[hist_idx_] = dr;
    hist_dt_s_[hist_idx_] = dt_s;
    hist_idx_ = (hist_idx_ + 1u) % k_speed_avg_window;
    if (hist_count_ < k_speed_avg_window) {
        hist_count_ += 1u;
    }

    // The newest min(window, filled) steps; hist_idx_ is the next slot to write.
    int64_t sum_dl = 0;
    int64_t sum_dr = 0;
    float sum_dt = 0.0f;
    const size_t n = (speed_window_ < hist_count_) ? speed_window_ : hist_count_;
    for (size_t k = 1u; k <= n; ++k) {
        const size_t i = (hist_idx_ + k_speed_avg_window - k) % k_speed_avg_window;
        sum_dl += hist_dl_[i];
        sum_dr += hist_dr_[i];
        sum_dt += hist_dt_s_[i];
    }

    const float circ_l_m = 3.14159265358979323846f * wheel_diameter_l_m_;
    const float circ_r_m = 3.14159265358979323846f * wheel_diameter_r_m_;
    if (sum_dt > 1e-6f) {
        const float dist_l_m = (static_cast<float>(sum_dl) / cpr_l_) * circ_l_m;
        const float dist_r_m = (static_cast<float>(sum_dr) / cpr_r_) * circ_r_m;
        sample.left_speed_mps = dist_l_m / sum_dt;
        sample.right_speed_mps = dist_r_m / sum_dt;
    }

    sample.status = core::sample_status::ok;
    state_ = core::health_state::health_ok;
    latest_ = sample;

    if (out_mailbox_ != nullptr) {
        out_mailbox_->write(latest_);
    }
    return latest_;
}

core::health_report encoders_driver::health() const noexcept {
    core::health_report rep{};
    rep.dev_id = core::device_id::dev_encoders;
    rep.state = state_;
    rep.last_sample_us = latest_.timestamp_us;
    rep.error_count = error_count_;
    rep.drop_count = drop_count_;
    return rep;
}

void encoders_driver::safe() noexcept {
    latest_.left_speed_mps = 0.0f;
    latest_.right_speed_mps = 0.0f;
}

}  // namespace perabot::drivers
