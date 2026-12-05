#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "primitives.h"
#include "trapezoid_profile.h"
#include "units.h"

namespace {

bool approx_eq(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) <= eps;
}

// Floor sim for the profiled primitives (step 4c-2): the wheels follow their targets one tick late (wheel loops),
// the real robot turns drift_rad_per_m CCW per metre whichever way it drives (seen on the 4c-1 bench, ~3 deg/m),
// rotation is turn_scale x what the wheels imply (track error), and the IMU heading is imu_delay_ticks old.
struct sim_result {
    perabot::control::primitive_status status;
    float x_m;
    float y_m;
    float yaw_rad;
    float max_wheel_mps;
    int ticks;
};

sim_result run_sim(perabot::control::primitives& prim, perabot::core::pose start, bool drive, float amount,
                   float drift_rad_per_m, float turn_scale, int imu_delay_ticks, float track_m,
                   float kick_rad = 0.0f) {
    using perabot::control::primitive_status;
    const float dt = 0.005f;
    float yaw_hist[16]{};
    for (float& y : yaw_hist) y = start.angle_rad;
    perabot::core::pose est = start;
    float x = start.x_m, y = start.y_m, yaw = start.angle_rad;
    float vl = 0.0f, vr = 0.0f;  // applied wheel speeds (last tick's targets)
    if (drive) {
        prim.start_drive_distance(start, amount, 0.30f, 0ULL);
    } else {
        prim.start_turn_by(start, amount, 2.0f, 0ULL, 60000000ULL);  // by, not to: a 10-turn spin stays 3600 deg
    }
    sim_result r{primitive_status::running, 0, 0, 0, 0, 0};
    for (int i = 1; i <= 8000; ++i) {
        // plant: one tick with last tick's wheel speeds
        const float v = 0.5f * (vl + vr);
        const float w = turn_scale * (vr - vl) / track_m + drift_rad_per_m * std::fabs(v);
        x += v * dt * std::cos(yaw + 0.5f * w * dt);
        y += v * dt * std::sin(yaw + 0.5f * w * dt);
        yaw += w * dt;
        if (i > 20 && i <= 40) yaw += kick_rad / 20.0f;  // gear slack after a turn: a yaw jolt 0.1-0.2 s in
        for (int k = 15; k > 0; --k) yaw_hist[k] = yaw_hist[k - 1];
        yaw_hist[0] = yaw;
        est.x_m = x;
        est.y_m = y;
        est.angle_rad = perabot::core::wrap_angle_rad(yaw_hist[imu_delay_ticks]);
        const perabot::control::primitive_output out = prim.step(est, dt, static_cast<uint64_t>(i) * 5000ULL);
        r.ticks = i;
        if (out.status != primitive_status::running) {
            r.status = out.status;
            break;
        }
        vl = out.target.left_speed_mps;
        vr = out.target.right_speed_mps;
        r.max_wheel_mps = std::fmax(r.max_wheel_mps, std::fmax(std::fabs(vl), std::fabs(vr)));
    }
    r.x_m = x;
    r.y_m = y;
    r.yaw_rad = yaw;
    return r;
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

    // 5. Trapezoid profile: exact distance, symmetric, triangle when short.
    {
        perabot::control::trapezoid_profile tp;
        tp.start(1.0f, 0.3f, 0.5f);
        assert(approx_eq(tp.duration_s(), 0.6f + 1.0f / 0.3f - 0.6f + 0.6f, 1e-4f));
        assert(approx_eq(tp.at(0.6f).speed, 0.3f, 1e-4f));
        assert(approx_eq(tp.at(tp.duration_s() * 0.5f).pos, 0.5f, 1e-4f));
        assert(tp.at(tp.duration_s() + 0.01f).finished);
        assert(approx_eq(tp.at(tp.duration_s() + 0.01f).pos, 1.0f, 1e-6f));
        tp.start(-0.02f, 0.3f, 0.5f);  // triangle, backwards
        assert(tp.at(0.0f).speed == 0.0f && tp.at(tp.duration_s() * 0.5f).speed < 0.0f);
        assert(std::fabs(tp.at(tp.duration_s() * 0.5f).speed) < 0.3f);
        assert(approx_eq(tp.at(tp.duration_s()).pos, -0.02f, 1e-6f));
        float sum = 0.0f;  // integrating the speed gives the distance (what the wheel loops will do)
        tp.start(0.5f, 0.3f, 0.5f);
        for (float t = 0.005f; t <= tp.duration_s() + 0.005f; t += 0.005f) sum += tp.at(t).speed * 0.005f;
        assert(std::fabs(sum - 0.5f) < 0.002f);
    }

    // 6. Profiled drive with heading hold against the floor drift (4c-1: ~3 deg/m CCW), 20 ms IMU delay.
    {
        const float k_drift = 3.0f * perabot::core::k_deg_to_rad;  // per metre
        primitive_config c2 = cfg;
        c2.track_width_m = 0.1212f;
        c2.linear_accel_mps2 = 0.5f;
        c2.angular_accel_radps2 = 6.0f;
        c2.yaw_tolerance_rad = 0.01745f;
        c2.heading_kp_per_s = 8.0f;
        c2.max_heading_corr_radps = 1.0f;
        c2.settle_s = 0.15f;
        c2.finish_timeout_s = 1.0f;
        primitives held;
        held.set_config(c2);
        pose s0{};
        const sim_result d = run_sim(held, s0, true, 1.0f, k_drift, 1.0f, 4, 0.1212f);
        assert(d.status == primitive_status::completed);
        assert(std::fabs(d.x_m - 1.0f) < 0.003f);
        assert(std::fabs(d.y_m) < 0.005f);                                   // < 5 mm sideways
        assert(std::fabs(d.yaw_rad) < 0.5f * perabot::core::k_deg_to_rad);  // heading held within 0.5 deg
        std::printf("  drive 1 m held: x %.4f y %+.4f yaw %+.2f deg, %d ticks\n", d.x_m, d.y_m,
                    d.yaw_rad * perabot::core::k_rad_to_deg, d.ticks);

        primitive_config c0 = c2;  // same without heading feedback: the drift is real in the sim
        c0.heading_kp_per_s = 0.0f;
        primitives open;
        open.set_config(c0);
        const sim_result o = run_sim(open, s0, true, 1.0f, k_drift, 1.0f, 4, 0.1212f);
        assert(std::fabs(o.yaw_rad) > 2.5f * perabot::core::k_deg_to_rad);
        assert(std::fabs(o.y_m) > 0.015f);
        std::printf("  drive 1 m open: y %+.4f yaw %+.2f deg\n", o.y_m, o.yaw_rad * perabot::core::k_rad_to_deg);

        // Backwards: same drift sign (CCW whichever way it drives), still held.
        const sim_result b = run_sim(held, s0, true, -1.0f, k_drift, 1.0f, 4, 0.1212f);
        assert(b.status == primitive_status::completed);
        assert(std::fabs(b.x_m + 1.0f) < 0.003f && std::fabs(b.y_m) < 0.005f);

        // 7. Turns with a 3 % rotation scale error (track) and the IMU delay: still end within 1 deg.
        const float turns[] = {perabot::core::k_half_pi, -perabot::core::k_half_pi, perabot::core::k_pi,
                               -perabot::core::k_pi, 2.0f * perabot::core::k_pi};
        for (const float a : turns) {
            primitives t;
            t.set_config(c2);
            const sim_result r = run_sim(t, s0, false, a, 0.0f, 0.97f, 4, 0.1212f);
            const float err = perabot::core::wrap_angle_rad(r.yaw_rad - a);
            assert(std::fabs(r.yaw_rad - a) < 0.1f);  // turned the way it was told (not the short way)
            std::printf("  turn %+.0f deg: end %+.2f deg off, %s, %d ticks\n", a * perabot::core::k_rad_to_deg,
                        err * perabot::core::k_rad_to_deg,
                        r.status == primitive_status::completed ? "completed" : "NOT completed", r.ticks);
            assert(r.status == primitive_status::completed);
            assert(std::fabs(err) <= 1.0f * perabot::core::k_deg_to_rad);
        }
        // Without IMU feedback the same turn misses by the 3 %: 2.7 deg on 90.
        primitive_config cn = c2;
        cn.heading_kp_per_s = 0.0f;
        cn.finish_timeout_s = 0.2f;
        primitives tn;
        tn.set_config(cn);
        const sim_result rn = run_sim(tn, s0, false, perabot::core::k_half_pi, 0.0f, 0.97f, 4, 0.1212f);
        assert(rn.status == primitive_status::timed_out);
    }

    // 8. Line hold (4c-2b): a 2 deg jolt at the start plus the 3 deg/m drift. Heading hold alone leaves the
    //    sideways offset it picked up; with the line hold it steers back onto the start line, both directions.
    {
        const float k_drift = 3.0f * perabot::core::k_deg_to_rad;
        const float k_kick = 2.0f * perabot::core::k_deg_to_rad;
        primitive_config ch = cfg;
        ch.track_width_m = 0.1212f;
        ch.linear_accel_mps2 = 0.5f;
        ch.angular_accel_radps2 = 6.0f;
        ch.yaw_tolerance_rad = 0.00873f;
        ch.heading_kp_per_s = 8.0f;
        ch.max_heading_corr_radps = 1.0f;
        ch.settle_s = 0.15f;
        ch.finish_timeout_s = 1.0f;
        primitives h;
        h.set_config(ch);
        pose s0{};
        const sim_result a = run_sim(h, s0, true, 1.0f, k_drift, 1.0f, 4, 0.1212f, k_kick);
        primitive_config cl = ch;
        cl.line_kp_rad_per_m = 10.0f;
        cl.max_line_corr_rad = 0.05236f;
        primitives l;
        l.set_config(cl);
        const sim_result b = run_sim(l, s0, true, 1.0f, k_drift, 1.0f, 4, 0.1212f, k_kick);
        std::printf("  jolt + drift, 1 m: heading only y %+.1f mm, line hold y %+.1f mm (yaw %+.2f deg)\n",
                    a.y_m * 1000.0f, b.y_m * 1000.0f, b.yaw_rad * perabot::core::k_rad_to_deg);
        assert(b.status == primitive_status::completed);
        assert(std::fabs(a.y_m) > 0.001f);
        assert(std::fabs(b.y_m) < 0.0015f && std::fabs(b.x_m - 1.0f) < 0.003f);
        const sim_result c = run_sim(l, s0, true, -1.0f, k_drift, 1.0f, 4, 0.1212f, k_kick);
        std::printf("  same backwards: y %+.1f mm\n", c.y_m * 1000.0f);
        assert(c.status == primitive_status::completed && std::fabs(c.y_m) < 0.0015f);
        // Turns still finish inside the tighter 0.5 deg with the 3 % scale error, a 10-turn spin included.
        const float turns[] = {perabot::core::k_half_pi, -perabot::core::k_half_pi, 3.0f, 20.0f * perabot::core::k_pi};
        for (const float t : turns) {
            primitives q;
            q.set_config(cl);
            const sim_result r = run_sim(q, s0, false, t, 0.0f, 0.97f, 4, 0.1212f);
            const float err = perabot::core::wrap_angle_rad(r.yaw_rad - t);
            std::printf("  turn %+.0f deg: %+.2f deg off, %s, %.1f s\n", t * perabot::core::k_rad_to_deg,
                        err * perabot::core::k_rad_to_deg,
                        r.status == primitive_status::completed ? "completed" : "NOT completed", r.ticks * 0.005f);
            assert(r.status == primitive_status::completed && std::fabs(err) <= 0.00873f);
        }
    }

    std::printf("test_primitives passed\n");
    return 0;
}
