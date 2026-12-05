// Step 5a: follow_path with the path_follower tracker on a floor sim (same plant as the 4c tests: wheels one tick
// late, 3 deg/m CCW drift, IMU heading 20 ms old). Paths: L corner, detour dogleg, grid staircase, replan halfway,
// start facing away. Prints the numbers the bench will check: worst distance from the path on straights and at
// corners, goal error, time, and the largest speed / turn-rate step per tick (jerk).
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "primitives.h"
#include "tuning.h"
#include "units.h"

using perabot::control::primitive_config;
using perabot::control::primitive_status;
using perabot::control::primitives;
using perabot::core::pose;

namespace {

constexpr float k_dt = 0.005f;
constexpr float k_track = 0.1212f;
float g_sharp_rad = perabot::config::tuning::path_sharp_corner_rad;  // path_sharp_corner_rad for the next run

primitive_config cfg() {
    primitive_config c{};
    c.track_width_m = k_track;
    c.max_linear_mps = 0.70f;
    c.max_angular_radps = 2.0f;
    c.linear_accel_mps2 = 0.5f;
    c.angular_accel_radps2 = 6.0f;
    c.dist_tolerance_m = perabot::config::tuning::path_goal_tol_m;
    c.yaw_tolerance_rad = 0.00873f;
    c.lookahead_m = perabot::config::tuning::pursuit_lookahead_max_m;
    c.default_timeout_us = 30000000ULL;
    c.settle_s = 0.15f;
    c.path_lookahead_min_m = perabot::config::tuning::pursuit_lookahead_min_m;
    c.max_lat_accel_mps2 = perabot::config::tuning::path_max_lat_accel_mps2;
    c.path_goal_gain_per_s = perabot::config::tuning::path_goal_gain_per_s;
    c.path_sharp_corner_rad = g_sharp_rad;
    return c;
}

struct poly {
    float x[128];
    float y[128];
    size_t n;
};

// Distance from (x, y) to the polyline, and the distance to its nearest inner corner.
void dist_to(const poly& p, float x, float y, float& d_path, float& d_corner) {
    d_path = 1e9f;
    d_corner = 1e9f;
    for (size_t j = 0; j + 1 < p.n; ++j) {
        const float sx = p.x[j + 1] - p.x[j];
        const float sy = p.y[j + 1] - p.y[j];
        const float l2 = sx * sx + sy * sy;
        float t = ((x - p.x[j]) * sx + (y - p.y[j]) * sy) / l2;
        t = perabot::core::clamp_float(t, 0.0f, 1.0f);
        const float dx = p.x[j] + t * sx - x;
        const float dy = p.y[j] + t * sy - y;
        d_path = std::fmin(d_path, std::sqrt(dx * dx + dy * dy));
    }
    for (size_t j = 1; j + 1 < p.n; ++j) {
        // only real corners (direction change > 10 deg) count
        const float h1 = std::atan2(p.y[j] - p.y[j - 1], p.x[j] - p.x[j - 1]);
        const float h2 = std::atan2(p.y[j + 1] - p.y[j], p.x[j + 1] - p.x[j]);
        if (std::fabs(perabot::core::wrap_angle_rad(h2 - h1)) < 0.17f) continue;
        d_corner = std::fmin(d_corner, std::hypot(p.x[j] - x, p.y[j] - y));
    }
}

struct result {
    primitive_status status;
    float max_straight_m;  // worst distance from the path further than 0.12 m from any corner
    float max_corner_m;    // worst within 0.12 m of a corner (= corner cut / swing)
    float goal_err_m;
    float time_s;
    float max_dv;          // largest vx step in one tick, m/s
    float max_dw;          // largest omega step in one tick, rad/s
    int limits[6];         // ticks per path_limit
};

// replan_at_x < 0: no replan. Else when the robot passes x, the path switches to `after` (measured against it).
// measure: judge the distance against this path instead (a staircase against the line it stands for).
result run(const poly& path, pose start, float speed, const poly* after = nullptr, float replan_at_x = -1.0f,
           const poly* measure = nullptr) {
    primitives prim;
    prim.set_config(cfg());
    float x = start.x_m, y = start.y_m, yaw = start.angle_rad;
    float yaw_hist[8];
    for (float& h : yaw_hist) h = yaw;
    float vl = 0.0f, vr = 0.0f, last_vx = 0.0f, last_w = 0.0f;
    const float drift = 3.0f * perabot::core::k_deg_to_rad;
    const poly* cur = &path;
    bool replanned = false;
    prim.start_follow_path(path.x, path.y, path.n, speed, 0ULL);
    result r{primitive_status::running, 0, 0, 0, 0, 0, 0, {}};
    for (int i = 1; i <= 8000; ++i) {
        const float v = 0.5f * (vl + vr);
        const float w = (vr - vl) / k_track + drift * std::fabs(v);
        x += v * k_dt * std::cos(yaw + 0.5f * w * k_dt);
        y += v * k_dt * std::sin(yaw + 0.5f * w * k_dt);
        yaw += w * k_dt;
        for (int k = 7; k > 0; --k) yaw_hist[k] = yaw_hist[k - 1];
        yaw_hist[0] = yaw;
        if (after != nullptr && !replanned && x >= replan_at_x) {
            prim.update_path(after->x, after->y, after->n);
            cur = after;
            replanned = true;
        }
        pose est{};
        est.x_m = x;
        est.y_m = y;
        est.angle_rad = perabot::core::wrap_angle_rad(yaw_hist[4]);
        const auto out = prim.step(est, k_dt, static_cast<uint64_t>(i) * 5000ULL);
        r.time_s = i * k_dt;
        float dp = 0.0f, dc = 0.0f;
        dist_to((measure != nullptr) ? *measure : *cur, x, y, dp, dc);
        if (dc < 0.12f) {
            r.max_corner_m = std::fmax(r.max_corner_m, dp);
        } else {
            r.max_straight_m = std::fmax(r.max_straight_m, dp);
        }
        const float vx = prim.twist_vx_mps();
        const float wz = prim.twist_omega_radps();
        r.max_dv = std::fmax(r.max_dv, vx - last_vx);  // speed-ups only (stops may drop a few mm/s)
        if (std::getenv("PT_DEBUG") != nullptr && (std::fabs(vx - last_vx) > 0.02f || dp > 0.010f)) {
            std::printf("    t %.3f x %.3f y %.3f yaw %.1f vx %.3f->%.3f w %.2f dp %.1f mm lim %d rem %.3f\n", i * k_dt, x, y,
                        yaw * perabot::core::k_rad_to_deg, last_vx, vx, wz, dp * 1000.0f,
                        static_cast<int>(prim.path_track().limit), prim.path_track().remaining_m);
        }
        r.max_dw = std::fmax(r.max_dw, std::fabs(wz - last_w));
        last_vx = vx;
        last_w = wz;
        ++r.limits[static_cast<int>(prim.path_track().limit)];
        if (out.status != primitive_status::running) {
            r.status = out.status;
            break;
        }
        vl = out.target.left_speed_mps;
        vr = out.target.right_speed_mps;
    }
    r.goal_err_m = std::hypot(x - cur->x[cur->n - 1], y - cur->y[cur->n - 1]);
    return r;
}

void report(const char* name, const result& r) {
    std::printf("  %-10s %s  straight %4.1f mm  corner %4.1f mm  goal %4.1f mm  %5.2f s  dv %.3f  dw %.2f"
                "  [cruise %d accel %d corner %d curv %d goal %d spin %d]\n",
                name, r.status == primitive_status::completed ? "ok  " : "FAIL", r.max_straight_m * 1000.0f,
                r.max_corner_m * 1000.0f, r.goal_err_m * 1000.0f, r.time_s, r.max_dv, r.max_dw, r.limits[0],
                r.limits[1], r.limits[2], r.limits[3], r.limits[4], r.limits[5]);
    std::fflush(stdout);
}

void add(poly& p, float x, float y) {
    p.x[p.n] = x;
    p.y[p.n] = y;
    ++p.n;
}

}  // namespace

int main() {
    const pose s0{};
    const float k_speed = 0.30f;

    poly l{};
    add(l, 0.0f, 0.0f);
    add(l, 0.6f, 0.0f);
    add(l, 0.6f, 0.4f);
    const result rl = run(l, s0, k_speed);
    report("L", rl);

    poly dog{};
    add(dog, 0.0f, 0.0f);
    add(dog, 0.3f, 0.0f);
    add(dog, 0.5f, 0.2f);
    add(dog, 0.9f, 0.2f);
    add(dog, 1.1f, 0.0f);
    add(dog, 1.4f, 0.0f);
    const result rd = run(dog, s0, k_speed);
    report("dogleg", rd);

    // A* zig-zag (8-connected, 2.5 cm cells) on a 2:1 slope: x step, diagonal step, ... then straight on in x.
    // Judged against the line it stands for; the zig-zag points themselves are up to 11 mm off that line.
    poly st{};
    add(st, 0.0f, 0.0f);
    for (int k = 0; k < 12; ++k) {
        add(st, st.x[st.n - 1] + 0.025f, st.y[st.n - 1]);
        add(st, st.x[st.n - 1] + 0.025f, st.y[st.n - 1] + 0.025f);
    }
    for (int k = 0; k < 16; ++k) add(st, st.x[st.n - 1] + 0.025f, st.y[st.n - 1]);
    poly st_line{};
    add(st_line, 0.0f, 0.0f);
    add(st_line, 0.6f, 0.3f);
    add(st_line, 1.0f, 0.3f);
    pose s27{};
    s27.angle_rad = std::atan2(1.0f, 2.0f);
    const result rs = run(st, s27, k_speed, nullptr, -1.0f, &st_line);
    report("zigzag", rs);

    poly a{};
    for (int k = 0; k <= 48; ++k) add(a, 0.025f * k, 0.0f);
    poly b{};
    add(b, 0.40f, 0.0f);
    add(b, 0.50f, 0.0f);
    add(b, 0.65f, 0.15f);
    add(b, 1.20f, 0.15f);
    const result rr = run(a, s0, k_speed, &b, 0.40f);
    report("replan", rr);

    pose side{};
    side.angle_rad = perabot::core::k_half_pi;  // facing 90 deg away from the path
    const result ri = run(l, side, k_speed);
    report("facing 90", ri);

    // Same dogleg with 45 deg corners rounded by pursuit instead of stop + turn (sharp threshold 50 deg).
    g_sharp_rad = 0.8727f;
    const result rd50 = run(dog, s0, k_speed);
    report("dogleg r45", rd50);
    const result rr50 = run(a, s0, k_speed, &b, 0.40f);
    report("replan r45", rr50);
    g_sharp_rad = perabot::config::tuning::path_sharp_corner_rad;

    const result* all[] = {&rl, &rd, &rs, &rr, &ri};
    for (const result* r : all) {
        assert(r->status == primitive_status::completed);
        assert(r->goal_err_m < 0.005f);
        assert(r->max_straight_m < ((r == &rs) ? 0.008f : 0.005f));
        assert(r->max_dv <= 0.5f * k_dt + 1e-4f);  // vx never speeds up faster than the accel limit
    }
    std::printf("test_path_track passed\n");
    return 0;
}
