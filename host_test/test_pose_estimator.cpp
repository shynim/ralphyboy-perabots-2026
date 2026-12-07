#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "pose_estimator.h"
#include "units.h"

namespace {

bool approx_eq(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) <= eps;
}

perabot::core::wheel_sample make_wheels(uint64_t t_us,
                                        uint32_t seq,
                                        int32_t l_cnt,
                                        int32_t r_cnt,
                                        float l_mps,
                                        float r_mps) {
    perabot::core::wheel_sample w{};
    w.timestamp_us = t_us;
    w.seq = seq;
    w.status = perabot::core::sample_status::ok;
    w.left_count = l_cnt;
    w.right_count = r_cnt;
    w.left_speed_mps = l_mps;
    w.right_speed_mps = r_mps;
    return w;
}

perabot::core::imu_sample make_imu(uint64_t t_us, uint32_t seq, float yaw_rad) {
    perabot::core::imu_sample s{};
    s.timestamp_us = t_us;
    s.seq = seq;
    s.status = perabot::core::sample_status::ok;
    s.frame_index = static_cast<uint8_t>(seq & 0xFFu);
    s.yaw_rad = yaw_rad;
    s.pitch_rad = 0.0f;
    s.roll_rad = 0.0f;
    s.accel_x = 0.0f;
    s.accel_y = 0.0f;
    s.accel_z = 9.81f;
    return s;
}

}  // namespace

int main() {
    using perabot::core::deg_to_rad;
    using perabot::core::pose;
    using perabot::core::pose_correction;
    using perabot::estimation::pose_estimator;

    pose init_pose{};
    init_pose.timestamp_us = 0;
    init_pose.seq = 0;
    init_pose.x_m = 0.0f;
    init_pose.y_m = 0.0f;
    init_pose.angle_rad = 0.0f;
    init_pose.speed_mps = 0.0f;
    init_pose.turn_rate_radps = 0.0f;
    init_pose.quality = 1.0f;

    pose_estimator est;
    est.init(init_pose, 0.122f, 0.0f, 0.0f);

    // Straight drive at 0.20 m/s for 5 ms -> 0.001 m advance per step.
    pose p = est.step(0.005f, make_wheels(5000, 1, 10, 10, 0.20f, 0.20f),
                      make_imu(5000, 1, 0.0f), nullptr, 5000);
    assert(approx_eq(p.x_m, 0.001f));
    assert(approx_eq(p.y_m, 0.0f));
    assert(approx_eq(p.angle_rad, 0.0f));

    // Pose correction step clamping: 2 cm -> 5 mm, 3 deg -> 0.5 deg.
    pose_correction corr{};
    corr.timestamp_us = 10000;
    corr.seq = 1;
    corr.dx_m = 0.02f;
    corr.dy_m = -0.01f;
    corr.d_angle_rad = deg_to_rad(3.0f);
    corr.confidence = 0.9f;
    corr.snap_node = false;

    p = est.step(0.005f, make_wheels(10000, 2, 20, 20, 0.20f, 0.20f),
                 make_imu(10000, 2, 0.0f), &corr, 10000);
    assert(approx_eq(p.x_m, 0.001f + 0.001f + 0.005f));
    assert(approx_eq(p.y_m, -0.005f));
    assert(approx_eq(p.angle_rad, deg_to_rad(0.5f)));
    // The rest follows in steps (same correction passed again: not re-applied), then nothing more: 2 cm, 1 cm, 3 deg
    // in total, and the heading stays corrected although the IMU still says 0.
    for (uint64_t k = 3u; k < 20u; ++k) {
        const uint64_t t = k * 5000u;
        p = est.step(0.005f, make_wheels(t, static_cast<uint32_t>(k), 20, 20, 0.0f, 0.0f),
                     make_imu(t, static_cast<uint32_t>(k), 0.0f), (k < 6u) ? &corr : nullptr, t);
    }
    assert(approx_eq(p.x_m, 0.001f + 0.001f + 0.02f, 1e-4f));
    assert(approx_eq(p.y_m, -0.01f, 1e-4f));
    assert(approx_eq(p.angle_rad, deg_to_rad(3.0f), 1e-4f));

    // Counts mode (4c-2): distance and turn from counts x m/count, whatever the speed fields say.
    pose_estimator ec;
    ec.init(init_pose, 0.1212f, 0.0f, 0.0f);
    ec.set_wheel_scale(0.0001f, 0.0001f);
    (void)ec.step(0.005f, make_wheels(5000, 1, 0, 0, 0.0f, 0.0f), make_imu(5000, 1, 0.0f), nullptr, 5000);
    // 1000 counts each = 0.1 m straight; speeds deliberately wrong (a lagging filter).
    p = ec.step(0.005f, make_wheels(10000, 2, 1000, 1000, 0.05f, 0.05f), make_imu(10000, 2, 0.0f), nullptr, 10000);
    assert(approx_eq(p.x_m, 0.1f, 1e-5f));
    assert(approx_eq(p.y_m, 0.0f, 1e-5f));
    // Unequal counts with no IMU sample: heading from the encoders, (dR - dL) / track.
    perabot::core::imu_sample no_imu = make_imu(15000, 3, 0.0f);
    no_imu.status = perabot::core::sample_status::stale;
    pose_estimator ed;
    ed.init(init_pose, 0.1212f, 0.0f, 0.0f);
    ed.set_wheel_scale(0.0001f, 0.0001f);
    (void)ed.step(0.005f, make_wheels(5000, 1, 0, 0, 0.0f, 0.0f), no_imu, nullptr, 5000);
    p = ed.step(0.005f, make_wheels(10000, 2, -60, 60, 0.0f, 0.0f), no_imu, nullptr, 10000);
    assert(approx_eq(p.angle_rad, 0.012f / 0.1212f, 1e-5f));

    std::printf("test_pose_estimator passed\n");
    return 0;
}
