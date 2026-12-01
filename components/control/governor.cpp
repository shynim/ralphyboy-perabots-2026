#include "governor.h"

#include <cmath>

#include "units.h"

namespace perabot::control {

void governor::set_limits(float stop_dist_m,
                        float caution_dist_m,
                        float max_wheel_mps,
                        uint64_t heartbeat_timeout_us) noexcept {
    stop_dist_m_ = (stop_dist_m > 0.02f) ? stop_dist_m : k_default_stop_dist_m;
    caution_dist_m_ =
        (caution_dist_m > stop_dist_m_ + 0.02f) ? caution_dist_m : (stop_dist_m_ + 0.15f);
    max_wheel_mps_ = (max_wheel_mps > 0.05f) ? max_wheel_mps : k_default_max_wheel_mps;
    heartbeat_timeout_us_ =
        (heartbeat_timeout_us > 0ULL) ? heartbeat_timeout_us : k_default_heartbeat_timeout_us;
}

void governor::clear_stop_latch() noexcept {
    stop_latched_ = false;
}

core::wheel_target governor::filter_target(const core::wheel_target& desired,
                                         const core::pose& current_pose,
                                         const core::obstacle_summary& lidar_obs,
                                         const core::sonar_sample sonars[5],
                                         uint64_t now_us,
                                         uint64_t last_heartbeat_us,
                                         governor_status* out_status) noexcept {
    (void)current_pose;

    float min_clear = 10.0f;
    bool has_reading = false;

    if (lidar_obs.status == core::sample_status::ok) {
        if (std::isfinite(lidar_obs.min_front_range_m) && lidar_obs.min_front_range_m > 0.0f) {
            min_clear = lidar_obs.min_front_range_m;
            has_reading = true;
        }
        for (size_t s = 0u; s < 8u; ++s) {
            if (!lidar_obs.sector_valid[s]) {
                continue;
            }
            const float r = lidar_obs.sector_min_range_m[s];
            if (std::isfinite(r) && r > 0.0f && r < min_clear) {
                min_clear = r;
                has_reading = true;
            }
        }
    }

    if (sonars != nullptr) {
        for (size_t i = 0u; i < 5u; ++i) {
            const core::sonar_sample& sm = sonars[i];
            if (sm.status != core::sample_status::ok || sm.no_echo || sm.stuck) {
                continue;
            }
            if (!std::isfinite(sm.range_m) || sm.range_m <= 0.0f) {
                continue;
            }
            if (sm.range_m < min_clear) {
                min_clear = sm.range_m;
                has_reading = true;
            }
        }
    }

    if (!has_reading) {
        min_clear = caution_dist_m_;
    }

    const bool stale =
        (last_heartbeat_us == 0ULL) ||
        (now_us > last_heartbeat_us && (now_us - last_heartbeat_us) > heartbeat_timeout_us_);

    const bool obstacle_too_close = (min_clear <= stop_dist_m_);
    if (obstacle_too_close) {
        stop_latched_ = true;
    }

    float scale = 1.0f;
    governor_state state = governor_state::nominal;

    if (stale || stop_latched_) {
        scale = 0.0f;
        state = governor_state::stop;
    } else if (min_clear < caution_dist_m_) {
        const float span = caution_dist_m_ - stop_dist_m_;
        const float raw_ratio = (span > 1e-4f) ? ((min_clear - stop_dist_m_) / span) : 0.0f;
        scale = core::clamp_float(raw_ratio, 0.20f, 1.0f);
        state = governor_state::caution;
    }

    core::wheel_target out{};
    out.left_speed_mps =
        core::clamp_float(desired.left_speed_mps * scale, -max_wheel_mps_, max_wheel_mps_);
    out.right_speed_mps =
        core::clamp_float(desired.right_speed_mps * scale, -max_wheel_mps_, max_wheel_mps_);

    if (out_status != nullptr) {
        out_status->state = state;
        out_status->stop_latched = stop_latched_;
        out_status->heartbeat_stale = stale;
        out_status->speed_scale = scale;
        out_status->min_clearance_m = min_clear;
    }

    return out;
}

}  // namespace perabot::control
