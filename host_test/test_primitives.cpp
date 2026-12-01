#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "primitives.h"
#include "units.h"

namespace {

bool approx_eq(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) <= eps;
}

}  // namespace

int main() {
    using perabot::control::primitive_config;
    using perabot::control::primitive_output;
    using perabot::control::primitive_status;
    using perabot::control::primitives;
    using perabot::core::k_half_pi;
    using perabot::core::pose;

    primitives prim;
    primitive_config cfg{};
    cfg.track_width_m = 0.122f;
    cfg.max_linear_mps = 0.45f;
    cfg.max_angular_radps = 2.00f;
    cfg.linear_accel_mps2 = 1.00f;
    cfg.angular_accel_radps2 = 4.00f;
    cfg.dist_tolerance_m = 0.025f;
    cfg.yaw_tolerance_rad = 0.045f;
    cfg.lookahead_m = 0.10f;
    cfg.default_timeout_us = 10000000ULL;
    prim.set_config(cfg);

    pose p{};
    p.x_m = 0.0f;
    p.y_m = 0.0f;
    p.angle_rad = 0.0f;

    // 1. DriveDistance forward 0.20 m.
    prim.start_drive_distance(p, 0.20f, 0.20f, 0ULL);
    primitive_output out{};
    for (int i = 1; i <= 300; ++i) {
        const float dt = 0.005f;
        const uint64_t t_us = static_cast<uint64_t>(i) * 5000ULL;
        out = prim.step(p, dt, t_us);
        if (out.status != primitive_status::running) {
            break;
        }
        const float v_mid = 0.5f * (out.target.left_speed_mps + out.target.right_speed_mps);
        p.x_m += v_mid * dt * std::cos(p.angle_rad);
        p.y_m += v_mid * dt * std::sin(p.angle_rad);
    }
    assert(out.status == primitive_status::completed);
    assert(std::fabs(p.x_m - 0.20f) <= 0.03f);

    // 2. TurnTo +90 deg.
    prim.start_turn_to(p, k_half_pi, 1.50f, 2000000ULL);
    for (int i = 1; i <= 400; ++i) {
        const float dt = 0.005f;
        const uint64_t t_us = 2000000ULL + static_cast<uint64_t>(i) * 5000ULL;
        out = prim.step(p, dt, t_us);
        if (out.status != primitive_status::running) {
            break;
        }
        const float omega = (out.target.right_speed_mps - out.target.left_speed_mps) / cfg.track_width_m;
        p.angle_rad = perabot::core::wrap_angle_rad(p.angle_rad + omega * dt);
    }
    assert(out.status == primitive_status::completed);
    assert(std::fabs(perabot::core::wrap_angle_rad(p.angle_rad - k_half_pi)) <= 0.06f);

    // 3. FollowPath along a short path.
    const float px[3] = {p.x_m, p.x_m, p.x_m};
    const float py[3] = {p.y_m, p.y_m + 0.15f, p.y_m + 0.30f};
    prim.start_follow_path(px, py, 3u, 0.20f, 4000000ULL);
    for (int i = 1; i <= 500; ++i) {
        const float dt = 0.005f;
        const uint64_t t_us = 4000000ULL + static_cast<uint64_t>(i) * 5000ULL;
        out = prim.step(p, dt, t_us);
        if (out.status != primitive_status::running) {
            break;
        }
        const float v_mid = 0.5f * (out.target.left_speed_mps + out.target.right_speed_mps);
        const float omega = (out.target.right_speed_mps - out.target.left_speed_mps) / cfg.track_width_m;
        p.x_m += v_mid * dt * std::cos(p.angle_rad);
        p.y_m += v_mid * dt * std::sin(p.angle_rad);
        p.angle_rad = perabot::core::wrap_angle_rad(p.angle_rad + omega * dt);
    }
    assert(out.status == primitive_status::completed);

    // 4. Stop primitive.
    prim.start_stop(6000000ULL);
    out = prim.step(p, 0.005f, 6005000ULL);
    assert(out.status == primitive_status::completed);
    assert(approx_eq(out.target.left_speed_mps, 0.0f));
    assert(approx_eq(out.target.right_speed_mps, 0.0f));

    std::printf("test_primitives passed\n");
    return 0;
}
