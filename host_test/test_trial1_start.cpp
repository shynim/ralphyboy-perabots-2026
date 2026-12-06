// Trial 1 start: corner_fit (pose in the START square from one standing scan) + plan_start_exit (straight move
// until the robot may turn). Simulated LiDAR: walls of the Trial 1 field (door gap in the x = 1.22 wall), a few
// cubes near the start, 5 mm noise, 15 cm minimum range, a range scale error, and black surfaces that echo only
// within some angle of face-on. 200 random poses in the square, any heading.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>

#include "corner_fit.h"
#include "geometry.h"
#include "start_exit.h"
#include "units.h"

using namespace perabot;

namespace {

struct seg {
    float x0, y0, x1, y1;
};

seg s_segs[64];
int s_nseg = 0;

void add_seg(float x0, float y0, float x1, float y1) { s_segs[s_nseg++] = {x0, y0, x1, y1}; }

void add_cube(float cx, float cy) {
    const float h = 0.05f;
    add_seg(cx - h, cy - h, cx + h, cy - h);
    add_seg(cx + h, cy - h, cx + h, cy + h);
    add_seg(cx + h, cy + h, cx - h, cy + h);
    add_seg(cx - h, cy + h, cx - h, cy - h);
}

void build_world() {
    namespace g = config::geometry;
    add_seg(0.0f, 0.0f, 0.0f, g::trial1_field_length_m);                      // left
    add_seg(0.0f, 0.0f, g::trial1_field_width_m, 0.0f);                       // bottom
    add_seg(g::trial1_field_width_m, 0.0f, g::trial1_field_width_m, g::trial1_door_y0_m);  // right, below door
    add_seg(g::trial1_field_width_m, g::trial1_door_y1_m, g::trial1_field_width_m, g::trial1_field_length_m);
    add_seg(0.0f, g::trial1_field_length_m, g::trial1_field_width_m, g::trial1_field_length_m);  // top
    // Cubes roughly as Figure 6: a row along the bottom right, some up the left side.
    const float cubes[][2] = {{0.80f, 0.20f}, {0.90f, 0.15f}, {1.00f, 0.10f}, {1.10f, 0.10f},
                              {0.10f, 0.95f}, {0.20f, 1.05f}, {0.15f, 1.20f}, {0.55f, 0.65f}};
    for (const auto& c : cubes) add_cube(c[0], c[1]);
}

float urand() { return static_cast<float>(std::rand()) / static_cast<float>(RAND_MAX); }
float nrand() {
    const float u1 = std::fmax(urand(), 1e-6f);
    return std::sqrt(-2.0f * std::log(u1)) * std::cos(core::k_two_pi * urand());
}

// Range along a ray from (ox, oy) in direction a; incidence angle (rad from the surface normal) of the hit.
float cast(float ox, float oy, float a, float& inc) {
    const float dx = std::cos(a);
    const float dy = std::sin(a);
    float best = 1e9f;
    for (int i = 0; i < s_nseg; ++i) {
        const seg& s = s_segs[i];
        const float ex = s.x1 - s.x0;
        const float ey = s.y1 - s.y0;
        const float den = dx * ey - dy * ex;
        if (std::fabs(den) < 1e-9f) continue;
        const float t = ((s.x0 - ox) * ey - (s.y0 - oy) * ex) / den;
        const float u = ((s.x0 - ox) * dy - (s.y0 - oy) * dx) / den;
        if (t > 1e-4f && u >= 0.0f && u <= 1.0f && t < best) {
            best = t;
            const float len = std::hypot(ex, ey);
            inc = std::acos(std::fmin(1.0f, std::fabs(dx * ey - dy * ex) / len));
        }
    }
    return best;
}

struct scan_opts {
    float max_inc_rad;  // black: echo only this close to face-on
    float scale;        // LiDAR range scale error
    float true_beam_rad = config::tuning::sonar_half_beam_rad;  // the real sonars' beam (the fit assumes 15 deg)
};

float s_px[8000];
float s_py[8000];

size_t scan(const core::pose& r, const scan_opts& o) {
    size_t n = 0u;
    const float lx = r.x_m + config::geometry::lidar_pose.x_m * std::cos(r.angle_rad);
    const float ly = r.y_m + config::geometry::lidar_pose.x_m * std::sin(r.angle_rad);
    for (int rev = 0; rev < 12; ++rev) {
        for (int k = 0; k < 360; ++k) {
            const float a_rel = (static_cast<float>(k) + 0.37f * static_cast<float>(rev)) * core::k_deg_to_rad;
            float inc = 0.0f;
            const float d = cast(lx, ly, r.angle_rad + a_rel, inc);
            if (d > 6.0f || inc > o.max_inc_rad) continue;
            const float meas = d * o.scale + 0.005f * nrand();
            if (meas < 0.15f) continue;
            // Robot frame, as map_builder writes it (pose = 0 during the stand).
            s_px[n] = config::geometry::lidar_pose.x_m + meas * std::cos(a_rel);
            s_py[n] = meas * std::sin(a_rel);
            if (++n == 8000u) return n;
        }
    }
    return n;
}

// Footprint box clearance from the two start walls.
float body_clear(const core::pose& p) {
    namespace g = config::geometry;
    const float c = std::cos(p.angle_rad);
    const float s = std::sin(p.angle_rad);
    const float fx[4] = {g::footprint_front_m, g::footprint_front_m, -g::footprint_rear_m, -g::footprint_rear_m};
    const float fy[4] = {g::footprint_half_width_m, -g::footprint_half_width_m, g::footprint_half_width_m,
                         -g::footprint_half_width_m};
    float m = 1e9f;
    for (int k = 0; k < 4; ++k) {
        m = std::fmin(m, std::fmin(p.x_m + c * fx[k] - s * fy[k], p.y_m + s * fx[k] + c * fy[k]));
    }
    return m;
}

struct tally {
    int poses = 0;
    int ok = 0;          // accepted (LiDAR pose, or LiDAR heading + sonar position)
    int by_sonar = 0;    // ... with the position from the sonars
    int wrong = 0;       // accepted but > 15 mm or > 1.5 deg off: must never happen
    float worst_pos_m = 0.0f;
    float worst_angle_rad = 0.0f;
    float sum_pos_m = 0.0f;
};

tally run(const scan_opts& o, int poses, unsigned seed) {
    std::srand(seed);
    tally t{};
    perception::corner_fit_params prm{};
    while (t.poses < poses) {
        core::pose p{};
        p.x_m = 0.05f + 0.15f * urand();
        p.y_m = 0.05f + 0.15f * urand();
        p.angle_rad = core::wrap_angle_rad(core::k_two_pi * urand());
        if (body_clear(p) < 0.0f) continue;  // the robot must fit where it is placed (overlap of the box: skip)
        ++t.poses;
        const size_t n = scan(p, o);
        const perception::corner_fit_result r = perception::fit_start_corner(s_px, s_py, n, prm);
        float fx = r.x_m;
        float fy = r.y_m;
        if (!r.ok) {
            if (!r.heading_ok) continue;
            // Black near walls: the sonars give the position (3 mm noise, a ping now and then lost).
            float ranges[config::geometry::sonar_count];
            for (uint8_t i = 0u; i < config::geometry::sonar_count; ++i) {
                const float pr = perception::predict_start_sonar(p.x_m, p.y_m, p.angle_rad, i, o.true_beam_rad);
                ranges[i] = (std::isfinite(pr) && urand() > 0.05f) ? pr + 0.003f * nrand() : NAN;
            }
            const perception::sonar_fix sf = perception::fit_start_sonars(r.angle_rad, ranges, prm);
            if (!sf.ok) continue;
            fx = sf.x_m;
            fy = sf.y_m;
            ++t.by_sonar;
        }
        const float ep = std::hypot(fx - p.x_m, fy - p.y_m);
        const float ea = std::fabs(core::wrap_angle_rad(r.angle_rad - p.angle_rad));
        if (ep > 0.015f || ea > 1.5f * core::k_deg_to_rad) {
            ++t.wrong;
            if (std::getenv("SHOW_WRONG")) {
                std::printf("    WRONG true (%.3f %.3f %.1f) fit (%.3f %.3f %.1f) %s L%u/%u B%u/%u R%u T%u ru %.2f rms %.1f mm\n",
                            p.x_m, p.y_m, p.angle_rad * core::k_rad_to_deg, fx, fy, r.angle_rad * core::k_rad_to_deg,
                            r.ok ? "lidar" : "sonar", r.n_left, r.stretches_left, r.n_bottom, r.stretches_bottom, r.n_right,
                            r.n_top, r.runner_up, r.rms_m * 1000.0f);
            }
        }
        ++t.ok;
        t.sum_pos_m += ep;
        t.worst_pos_m = std::fmax(t.worst_pos_m, ep);
        t.worst_angle_rad = std::fmax(t.worst_angle_rad, ea);
    }
    return t;
}

void report(const char* name, const tally& t) {
    std::printf("  %-34s ok %3d/%3d (sonar %3d, WRONG %d)  pos mean %4.1f worst %4.1f mm  heading worst %4.2f deg\n",
                name, t.ok, t.poses, t.by_sonar, t.wrong,
                t.ok ? 1000.0f * t.sum_pos_m / static_cast<float>(t.ok) : 0.0f, 1000.0f * t.worst_pos_m,
                t.worst_angle_rad * core::k_rad_to_deg);
}

void test_start_exit() {
    std::srand(7u);
    int tried = 0;
    int ok = 0;
    int moved = 0;
    int turned = 0;
    float longest = 0.0f;
    while (tried < 2000) {
        core::pose p{};
        p.x_m = 0.05f + 0.15f * urand();
        p.y_m = 0.05f + 0.15f * urand();
        p.angle_rad = core::wrap_angle_rad(core::k_two_pi * urand());
        if (body_clear(p) < 0.0f) continue;
        ++tried;
        const planning::start_exit e = planning::plan_start_exit(p);
        if (!e.ok) continue;
        ++ok;
        if (e.first_m != 0.0f || e.turn_rad != 0.0f) ++moved;
        if (e.turn_rad != 0.0f) ++turned;
        longest = std::fmax(longest, std::fabs(e.first_m) + std::fabs(e.second_m));
        // Walk the way: the body never gets closer to a wall than at the start or 5 mm.
        const float need = std::fmin(0.005f, body_clear(p) - 0.002f) - 1e-3f;
        core::pose w = p;
        for (int j = 0; j <= 20; ++j) {
            core::pose q = p;
            q.x_m += e.first_m * static_cast<float>(j) / 20.0f * std::cos(p.angle_rad);
            q.y_m += e.first_m * static_cast<float>(j) / 20.0f * std::sin(p.angle_rad);
            assert(body_clear(q) >= need);
            w = q;
        }
        const float a0 = w.angle_rad;
        for (int j = 0; j <= 30; ++j) {
            w.angle_rad = a0 + e.turn_rad * static_cast<float>(j) / 30.0f;
            assert(body_clear(w) >= need);
        }
        const core::pose t = w;
        for (int j = 0; j <= 20; ++j) {
            w.x_m = t.x_m + e.second_m * static_cast<float>(j) / 20.0f * std::cos(t.angle_rad);
            w.y_m = t.y_m + e.second_m * static_cast<float>(j) / 20.0f * std::sin(t.angle_rad);
            assert(body_clear(w) >= need);
        }
        assert(std::fmin(w.x_m, w.y_m) >= config::geometry::max_safe_turn_in_place_radius_m + 0.01f - 1e-4f);
    }
    std::printf("  start exit: %d/%d poses can leave the corner (%d need a move, %d a turn too, longest %.0f mm)\n", ok,
                tried, moved, turned, longest * 1000.0f);
    assert(ok >= tried * 97 / 100);
}

}  // namespace

int main() {
    build_world();
    const tally a = run({core::k_half_pi, 1.0f}, 200, 1u);
    report("every surface echoes", a);
    const tally b = run({50.0f * core::k_deg_to_rad, 1.0f}, 200, 2u);
    report("black: echo within 50 deg of face-on", b);
    const tally c = run({50.0f * core::k_deg_to_rad, 1.025f}, 200, 3u);
    report("black 50 deg, range 2.5 % long", c);
    const tally d = run({50.0f * core::k_deg_to_rad, 0.975f}, 200, 4u);
    report("black 50 deg, range 2.5 % short", d);
    const tally e = run({30.0f * core::k_deg_to_rad, 1.0f}, 200, 5u);
    report("black: echo within 30 deg", e);
    const tally f = run({30.0f * core::k_deg_to_rad, 1.0f, 0.35f}, 200, 6u);
    report("black 30 deg, sonar beam 20 deg", f);
    const tally g = run({30.0f * core::k_deg_to_rad, 1.0f, 0.17f}, 200, 7u);
    report("black 30 deg, sonar beam 10 deg", g);
    for (const tally* t : {&a, &b, &c, &d, &e, &f, &g}) assert(t->wrong == 0);
    assert(a.ok >= 196 && a.worst_pos_m < 0.008f && a.worst_angle_rad < 1.0f * core::k_deg_to_rad);
    test_start_exit();
    std::printf("test_trial1_start passed\n");
    return 0;
}
