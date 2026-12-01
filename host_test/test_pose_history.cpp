#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "pose_history.h"
#include "units.h"

namespace {

bool approx_eq(float a, float b, float eps = 1e-4f) {
    return std::fabs(a - b) <= eps;
}

perabot::core::pose make_pose(uint64_t t_us, uint32_t seq, float x, float y, float yaw) {
    perabot::core::pose p{};
    p.timestamp_us = t_us;
    p.seq = seq;
    p.x_m = x;
    p.y_m = y;
    p.angle_rad = yaw;
    p.speed_mps = 0.2f;
    p.turn_rate_radps = 0.0f;
    p.quality = 1.0f;
    return p;
}

}  // namespace

int main() {
    using perabot::core::k_pi;
    using perabot::core::pose;
    using perabot::estimation::pose_history;

    pose_history hist;
    pose out{};
    assert(!hist.sample_at(1000, out));

    hist.push(make_pose(10000, 1, 0.0f, 0.0f, k_pi - 0.1f));
    hist.push(make_pose(20000, 2, 0.2f, 0.4f, -k_pi + 0.1f));
    assert(hist.sample_at(15000, out));
    assert(approx_eq(out.x_m, 0.1f));
    assert(approx_eq(out.y_m, 0.2f));
    assert(approx_eq(std::fabs(out.angle_rad), k_pi));

    assert(!hist.sample_at(9999, out));
    assert(!hist.sample_at(20001, out));

    hist.clear();
    for (uint32_t i = 0; i < 300; ++i) {
        const uint64_t t = static_cast<uint64_t>(i) * 5000ULL;
        hist.push(make_pose(t, i, 0.001f * static_cast<float>(i), 0.0f, 0.0f));
    }
    assert(hist.size() == pose_history::k_capacity);
    assert(!hist.sample_at(215000ULL, out));
    assert(hist.sample_at(222500ULL, out));
    assert(approx_eq(out.x_m, 0.0445f));

    std::printf("test_pose_history passed\n");
    return 0;
}
