#include "pose_estimator.h"

#include <cmath>

#include "units.h"

namespace perabot::estimation {

pose_estimator::pose_estimator() noexcept {
    state_.timestamp_us = 0;
    state_.seq = 0;
    state_.x_m = 0.0f;
    state_.y_m = 0.0f;
    state_.angle_rad = 0.0f;
    state_.speed_mps = 0.0f;
    state_.turn_rate_radps = 0.0f;
    state_.quality = 1.0f;
}

void pose_estimator::init(const core::pose& initial_pose,
                          float track_m,
                          float imu_yaw_offset_rad,
                          float imu_delay_ms) noexcept {
    state_ = initial_pose;
    track_m_ = (track_m > 1e-4f) ? track_m : 0.122f;
    imu_yaw_offset_rad_ = imu_yaw_offset_rad;
    imu_delay_us_ = imu_delay_ms * 1000.0f;

    has_prev_wheel_ = false;
    prev_left_count_ = 0;
    prev_right_count_ = 0;

    has_imu_ = false;
    last_imu_seq_ = 0;
    last_unwrapped_imu_yaw_ = 0.0f;
    last_imu_stamp_us_ = 0;

    slip_accum_us_ = 0;
    last_applied_corr_seq_ = 0;
    has_applied_corr_ = false;
    corr_left_dx_m_ = 0.0f;
    corr_left_dy_m_ = 0.0f;
    corr_left_da_rad_ = 0.0f;
}

void pose_estimator::set_wheel_scale(float m_per_count_left, float m_per_count_right) noexcept {
    m_per_count_l_ = (m_per_count_left > 0.0f) ? m_per_count_left : 0.0f;
    m_per_count_r_ = (m_per_count_right > 0.0f) ? m_per_count_right : 0.0f;
}

core::pose pose_estimator::step(float dt_sec,
                                const core::wheel_sample& wheels,
                                const core::imu_sample& imu,
                                const core::pose_correction* corr,
                                uint64_t now_us) noexcept {
    const float safe_dt = (dt_sec > 1e-5f) ? dt_sec : 0.005f;
    const uint64_t dt_us = static_cast<uint64_t>(safe_dt * 1000000.0f);

    float ds = 0.0f;
    float w_enc = 0.0f;

    if (!has_prev_wheel_) {
        has_prev_wheel_ = true;
        prev_left_count_ = wheels.left_count;
        prev_right_count_ = wheels.right_count;
        ds = 0.5f * (wheels.left_speed_mps + wheels.right_speed_mps) * safe_dt;
        w_enc = (wheels.right_speed_mps - wheels.left_speed_mps) / track_m_;
    } else {
        const int32_t d_left = wheels.left_count - prev_left_count_;
        const int32_t d_right = wheels.right_count - prev_right_count_;
        prev_left_count_ = wheels.left_count;
        prev_right_count_ = wheels.right_count;

        const float dist_l = (d_left != 0 || wheels.status != core::sample_status::ok)
                                 ? (static_cast<float>(d_left) *
                                    (wheels.left_speed_mps * safe_dt /
                                     ((d_left != 0) ? static_cast<float>(d_left) : 1.0f)))
                                 : (wheels.left_speed_mps * safe_dt);
        const float dist_r = (d_right != 0 || wheels.status != core::sample_status::ok)
                                 ? (static_cast<float>(d_right) *
                                    (wheels.right_speed_mps * safe_dt /
                                     ((d_right != 0) ? static_cast<float>(d_right) : 1.0f)))
                                 : (wheels.right_speed_mps * safe_dt);

        if (m_per_count_l_ > 0.0f && m_per_count_r_ > 0.0f) {
            // Counts are the ground truth of how far each wheel rolled this tick.
            const float dl_m = static_cast<float>(d_left) * m_per_count_l_;
            const float dr_m = static_cast<float>(d_right) * m_per_count_r_;
            (void)dist_l;
            (void)dist_r;
            ds = 0.5f * (dl_m + dr_m);
            w_enc = (dr_m - dl_m) / (track_m_ * safe_dt);
        } else if (wheels.status == core::sample_status::ok &&
            (std::fabs(wheels.left_speed_mps) > 1e-4f || std::fabs(wheels.right_speed_mps) > 1e-4f)) {
            ds = 0.5f * (wheels.left_speed_mps + wheels.right_speed_mps) * safe_dt;
            w_enc = (wheels.right_speed_mps - wheels.left_speed_mps) / track_m_;
        } else {
            // Fallback when speed fields are zeroed in synthetic count tests
            const float dl_m = static_cast<float>(d_left) * (wheels.left_speed_mps * safe_dt);
            const float dr_m = static_cast<float>(d_right) * (wheels.right_speed_mps * safe_dt);
            (void)dist_l;
            (void)dist_r;
            ds = 0.5f * (dl_m + dr_m);
            w_enc = (dr_m - dl_m) / (track_m_ * safe_dt);
        }
    }

    const bool imu_valid = (imu.status == core::sample_status::ok);
    if (imu_valid) {
        if (!has_imu_) {
            has_imu_ = true;
            last_imu_seq_ = imu.seq;
            last_unwrapped_imu_yaw_ = imu.yaw_rad;
            last_imu_stamp_us_ = imu.timestamp_us;
        } else if (imu.seq != last_imu_seq_ || imu.timestamp_us >= last_imu_stamp_us_) {
            const float delta = core::wrap_angle_rad(imu.yaw_rad -
                                                     core::wrap_angle_rad(last_unwrapped_imu_yaw_));
            last_unwrapped_imu_yaw_ += delta;
            last_imu_seq_ = imu.seq;
            last_imu_stamp_us_ = imu.timestamp_us;
        }
    }

    float target_heading = state_.angle_rad + w_enc * safe_dt;
    float turn_rate = w_enc;

    if (has_imu_ && imu_valid) {
        const uint64_t eff_stamp_us =
            (last_imu_stamp_us_ > static_cast<uint64_t>(std::fmax(0.0f, imu_delay_us_)))
                ? (last_imu_stamp_us_ - static_cast<uint64_t>(std::fmax(0.0f, imu_delay_us_)))
                : last_imu_stamp_us_;
        const float imu_age_sec =
            (now_us > eff_stamp_us)
                ? (static_cast<float>(now_us - eff_stamp_us) * 1e-6f)
                : 0.0f;
        const float clamped_age_sec = core::clamp_float(imu_age_sec, 0.0f, 0.25f);
        target_heading = core::wrap_angle_rad(last_unwrapped_imu_yaw_ +
                                              imu_yaw_offset_rad_ +
                                              w_enc * clamped_age_sec);

        const float heading_err = core::wrap_angle_rad(target_heading - state_.angle_rad);
        const float w_imu_implied = heading_err / safe_dt;
        if (std::fabs(w_enc - w_imu_implied) > k_slip_rate_diff_radps) {
            slip_accum_us_ += dt_us;
        } else {
            slip_accum_us_ = (slip_accum_us_ > dt_us) ? (slip_accum_us_ - dt_us) : 0ULL;
        }

        if (slip_accum_us_ >= k_slip_window_us) {
            turn_rate = w_imu_implied;
            state_.quality = core::clamp_float(state_.quality - 0.05f * (safe_dt / 0.005f),
                                               0.2f, 1.0f);
        } else {
            state_.quality = core::clamp_float(state_.quality + 0.01f * (safe_dt / 0.005f),
                                               0.2f, 1.0f);
        }
    } else {
        state_.quality = core::clamp_float(state_.quality - 0.02f * (safe_dt / 0.005f),
                                           0.2f, 1.0f);
    }

    const float mid_heading =
        core::wrap_angle_rad(state_.angle_rad + 0.5f * core::wrap_angle_rad(target_heading - state_.angle_rad));
    state_.x_m += ds * std::cos(mid_heading);
    state_.y_m += ds * std::sin(mid_heading);
    state_.angle_rad = target_heading;
    state_.speed_mps = ds / safe_dt;
    state_.turn_rate_radps = turn_rate;

    // A new correction replaces what is left of the last one; each tick applies at most k_max_corr_* of it (it
    // used to re-apply a clamped one in full every tick: an endless drift). The heading part also moves the IMU
    // offset, else the next tick's IMU heading would undo it.
    if (corr != nullptr && corr->confidence > 0.0f && (!has_applied_corr_ || corr->seq != last_applied_corr_seq_)) {
        last_applied_corr_seq_ = corr->seq;
        has_applied_corr_ = true;
        corr_left_dx_m_ = corr->dx_m;
        corr_left_dy_m_ = corr->dy_m;
        corr_left_da_rad_ = corr->d_angle_rad;
    }
    if (corr_left_dx_m_ != 0.0f || corr_left_dy_m_ != 0.0f || corr_left_da_rad_ != 0.0f) {
        const float max_angle_step = core::deg_to_rad(k_max_corr_angle_deg);
        const float step_dx = core::clamp_float(corr_left_dx_m_, -k_max_corr_pos_m, k_max_corr_pos_m);
        const float step_dy = core::clamp_float(corr_left_dy_m_, -k_max_corr_pos_m, k_max_corr_pos_m);
        const float step_da = core::clamp_float(corr_left_da_rad_, -max_angle_step, max_angle_step);
        state_.x_m += step_dx;
        state_.y_m += step_dy;
        state_.angle_rad = core::wrap_angle_rad(state_.angle_rad + step_da);
        imu_yaw_offset_rad_ += step_da;
        corr_left_dx_m_ -= step_dx;
        corr_left_dy_m_ -= step_dy;
        corr_left_da_rad_ -= step_da;
    }

    state_.timestamp_us = now_us;
    state_.seq += 1u;
    return state_;
}

core::pose pose_estimator::latest() const noexcept {
    return state_;
}

}  // namespace perabot::estimation
