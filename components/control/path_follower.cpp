#include "path_follower.h"

#include <cmath>

#include "units.h"

namespace perabot::control {

void path_follower::set_params(float lookahead_m,
                               float goal_tolerance_m,
                               float max_omega_radps) noexcept {
    lookahead_m_ = core::clamp_float(lookahead_m, k_min_lookahead_m, k_max_lookahead_m);
    goal_tolerance_m_ = (goal_tolerance_m > 0.01f) ? goal_tolerance_m : k_goal_tolerance_m;
    max_omega_radps_ = (max_omega_radps > 0.1f) ? max_omega_radps : k_max_omega_radps;
}

pursuit_output path_follower::compute_pursuit_target(const core::pose& current_pose,
                                                     const float* path_x_m,
                                                     const float* path_y_m,
                                                     size_t path_len,
                                                     float cruise_speed_mps) const noexcept {
    return compute_pursuit_target(current_pose, path_x_m, path_y_m, path_len,
                                  lookahead_m_, cruise_speed_mps);
}

pursuit_output path_follower::compute_pursuit_target(const core::pose& current_pose,
                                                     const float* path_x_m,
                                                     const float* path_y_m,
                                                     size_t path_len,
                                                     float lookahead_m,
                                                     float cruise_speed_mps) const noexcept {
    pursuit_output out{};
    out.valid = false;
    out.goal_reached = false;
    out.target_x_m = current_pose.x_m;
    out.target_y_m = current_pose.y_m;
    out.vx_mps = 0.0f;
    out.omega_radps = 0.0f;
    out.curvature_inv_m = 0.0f;

    if (path_x_m == nullptr || path_y_m == nullptr || path_len == 0u) {
        return out;
    }

    const float ld = core::clamp_float(lookahead_m, k_min_lookahead_m, k_max_lookahead_m);
    const float goal_x = path_x_m[path_len - 1u];
    const float goal_y = path_y_m[path_len - 1u];
    const float dx_goal = goal_x - current_pose.x_m;
    const float dy_goal = goal_y - current_pose.y_m;
    const float dist_to_goal = std::sqrt(dx_goal * dx_goal + dy_goal * dy_goal);

    out.valid = true;
    out.target_x_m = goal_x;
    out.target_y_m = goal_y;

    if (dist_to_goal <= goal_tolerance_m_) {
        out.goal_reached = true;
        out.vx_mps = 0.0f;
        out.omega_radps = 0.0f;
        out.curvature_inv_m = 0.0f;
        return out;
    }

    size_t closest_idx = 0u;
    float best_d2 = 1e30f;
    for (size_t i = 0u; i < path_len; ++i) {
        const float px = path_x_m[i] - current_pose.x_m;
        const float py = path_y_m[i] - current_pose.y_m;
        const float d2 = px * px + py * py;
        if (d2 <= best_d2) {
            best_d2 = d2;
            closest_idx = i;
        }
    }

    float chosen_x = goal_x;
    float chosen_y = goal_y;

    for (size_t i = closest_idx; i + 1u < path_len; ++i) {
        const float ax = path_x_m[i];
        const float ay = path_y_m[i];
        const float bx = path_x_m[i + 1u];
        const float by = path_y_m[i + 1u];

        const float seg_dx = bx - ax;
        const float seg_dy = by - ay;
        const float seg_len = std::sqrt(seg_dx * seg_dx + seg_dy * seg_dy);

        const float fx = ax - current_pose.x_m;
        const float fy = ay - current_pose.y_m;
        const float dist_a = std::sqrt(fx * fx + fy * fy);

        const float gx = bx - current_pose.x_m;
        const float gy = by - current_pose.y_m;
        const float dist_b = std::sqrt(gx * gx + gy * gy);

        if (dist_b >= ld && seg_len > 1e-6f) {
            float t_lo = 0.0f;
            float t_hi = 1.0f;
            for (int iter = 0; iter < 12; ++iter) {
                const float t_mid = 0.5f * (t_lo + t_hi);
                const float cand_x = ax + t_mid * seg_dx;
                const float cand_y = ay + t_mid * seg_dy;
                const float cdx = cand_x - current_pose.x_m;
                const float cdy = cand_y - current_pose.y_m;
                const float c_dist = std::sqrt(cdx * cdx + cdy * cdy);
                if (c_dist < ld) {
                    t_lo = t_mid;
                } else {
                    t_hi = t_mid;
                }
            }
            const float t_best = 0.5f * (t_lo + t_hi);
            chosen_x = ax + t_best * seg_dx;
            chosen_y = ay + t_best * seg_dy;
            break;
        }

        if (dist_a >= ld) {
            chosen_x = ax;
            chosen_y = ay;
            break;
        }
    }

    const float tx = chosen_x - current_pose.x_m;
    const float ty = chosen_y - current_pose.y_m;
    const float actual_ld = std::sqrt(tx * tx + ty * ty);
    if (actual_ld < 1e-5f) {
        out.goal_reached = true;
        return out;
    }

    const float world_bearing = std::atan2(ty, tx);
    const float alpha = core::wrap_angle_rad(world_bearing - current_pose.angle_rad);

    const float curvature = (2.0f * std::sin(alpha)) / actual_ld;
    const float safe_speed = (cruise_speed_mps > 0.0f) ? cruise_speed_mps : 0.0f;

    const float turn_scale = core::clamp_float(1.0f - 0.5f * (std::fabs(alpha) / core::k_pi),
                                               0.35f, 1.0f);
    const float vx = safe_speed * turn_scale;
    const float omega = core::clamp_float(vx * curvature, -max_omega_radps_, max_omega_radps_);

    out.target_x_m = chosen_x;
    out.target_y_m = chosen_y;
    out.vx_mps = vx;
    out.omega_radps = omega;
    out.curvature_inv_m = curvature;
    return out;
}

}  // namespace perabot::control
