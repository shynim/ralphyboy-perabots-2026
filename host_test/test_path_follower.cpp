#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "path_follower.h"
#include "units.h"

namespace {

bool approx_eq(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) <= eps;
}

}  // namespace

int main() {
    using perabot::control::path_follower;
    using perabot::control::pursuit_output;
    using perabot::core::pose;

    path_follower pf;
    pf.set_params(0.10f, 0.06f, 2.0f);

    const float px[3] = {0.0f, 0.20f, 0.50f};
    const float py[3] = {0.0f, 0.0f, 0.0f};

    pose p{};
    p.timestamp_us = 10000ULL;
    p.seq = 1u;
    p.x_m = 0.0f;
    p.y_m = 0.0f;
    p.angle_rad = 0.0f;
    p.speed_mps = 0.20f;
    p.turn_rate_radps = 0.0f;
    p.quality = 1.0f;

    const pursuit_output straight = pf.compute_pursuit_target(p, px, py, 3u, 0.20f);
    assert(straight.valid);
    assert(!straight.goal_reached);
    assert(approx_eq(straight.target_x_m, 0.10f));
    assert(approx_eq(straight.target_y_m, 0.0f));
    assert(approx_eq(straight.omega_radps, 0.0f));
    assert(straight.vx_mps > 0.15f);

    p.x_m = 0.46f;
    const pursuit_output done = pf.compute_pursuit_target(p, px, py, 3u, 0.20f);
    assert(done.valid);
    assert(done.goal_reached);
    assert(approx_eq(done.vx_mps, 0.0f));
    assert(approx_eq(done.omega_radps, 0.0f));

    std::printf("test_path_follower passed\n");
    return 0;
}
