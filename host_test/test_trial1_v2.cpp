// Trial 1 v2 perception on the host: the start wall fix (wall_fix) and the ultrasonic placer (sonar_placer).
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "sonar_placer.h"
#include "units.h"
#include "wall_fix.h"

using namespace perabot;

namespace {
float noise(float a) { return a * (2.0f * static_cast<float>(std::rand()) / RAND_MAX - 1.0f); }

// ---- wall fix: the robot spins at (cx, cy) in the TRUE frame; a black wall echoes only within 15 deg of face-on,
// up to 0.5 m; a cube at (0.55, 0.30) echoes too. The points are then expressed in a GUESS frame that is off by
// (rot_err, shift) - the fix must undo it.
void test_wall_fix(float cx, float cy, float rot_err, float ex, float ey) {
    static float xs[4000];
    static float ys[4000];
    size_t n = 0u;
    const float lx = cx;  // LiDAR ~ at the centre (7 mm)
    const float ly = cy;
    for (int d = 0; d < 360 * 6; ++d) {  // 6 turns of 1 deg beams
        const float a = static_cast<float>(d % 360) * core::k_deg_to_rad + 0.3f * static_cast<float>(d / 360);
        const float ca = std::cos(a);
        const float sa = std::sin(a);
        float best = 1e9f;
        float inc = 0.0f;
        if (ca < -1e-3f) {  // left wall x = 0
            const float t = -lx / ca;
            if (t < best && ly + t * sa > 0.0f) { best = t; inc = std::acos(std::fabs(ca)); }
        }
        if (sa < -1e-3f) {  // bottom wall y = 0
            const float t = -ly / sa;
            if (t < best && lx + t * ca > 0.0f) { best = t; inc = std::acos(std::fabs(sa)); }
        }
        // A cube face x = 0.55 between y 0.25 .. 0.35 (face-on to the robot when it looks +x).
        if (ca > 1e-3f) {
            const float t = (0.55f - lx) / ca;
            const float y = ly + t * sa;
            if (t < best && y > 0.25f && y < 0.35f) { best = t; inc = std::acos(std::fabs(ca)); }
        }
        if (best > 0.5f || best < 0.15f || inc > 15.0f * core::k_deg_to_rad || n >= 4000u) continue;
        const float px = lx + best * ca + noise(0.003f);
        const float py = ly + best * sa + noise(0.003f);
        // True -> guess frame: the guess is the true frame rotated by rot_err about the centre and shifted.
        const float c = std::cos(rot_err);
        const float s = std::sin(rot_err);
        xs[n] = c * (px - cx) - s * (py - cy) + cx + ex;
        ys[n] = s * (px - cx) + c * (py - cy) + cy + ey;
        ++n;
    }
    const float gx = cx + ex;  // the robot's guessed centre
    const float gy = cy + ey;
    perception::wall_fix_params p{};
    const perception::wall_fix_result f = perception::fit_start_walls(xs, ys, n, gx, gy, p);
    float x = gx;
    float y = gy;
    float h = 0.5f + rot_err;
    perception::apply_wall_fix(f, gx, gy, x, y, h);
    std::printf("wall fix err rot %+.1f deg shift %+.0f %+.0f mm: ok %d  L %u B %u  -> x %+.1f y %+.1f mm, h %+.2f deg\n",
                rot_err * core::k_rad_to_deg, ex * 1000, ey * 1000, f.ok, f.n_left, f.n_bottom, (x - cx) * 1000,
                (y - cy) * 1000, (h - 0.5f) * core::k_rad_to_deg);
    assert(f.ok);
    assert(std::fabs(x - cx) < 0.005f && std::fabs(y - cy) < 0.005f);
    assert(std::fabs(core::wrap_angle_rad(h - 0.5f)) < 0.6f * core::k_deg_to_rad);
}

// ---- sonar placer. A sonar at `off` metres ahead of the robot centre, axis = heading; the robot at (0, 0).
struct sim_sonar {
    float off;
    float sx(float h) const { return off * std::cos(h); }
    float sy(float h) const { return off * std::sin(h); }
};

// Echo of a flat face x = fx (normal -x toward the robot), heard within 42 deg.
float face_echo(float sx, float sy, float ax, float fx) {
    (void)sy;
    if (std::fabs(core::wrap_angle_rad(ax)) > 0.733f) return NAN;
    return fx - sx;
}
// Echo of a corner point (cx, cy), heard within 42 deg.
float point_echo(float sx, float sy, float ax, float cx, float cy) {
    const float vx = cx - sx;
    const float vy = cy - sy;
    if (std::fabs(core::wrap_angle_rad(std::atan2(vy, vx) - ax)) > 0.733f) return NAN;
    return std::hypot(vx, vy);
}

int run_rotation(bool face, float* last_x, float* last_y) {
    perception::sonar_placer sp;
    sp.reset();
    const sim_sonar s{0.095f};
    int placed = 0;
    uint64_t t = 0u;
    for (int k = -6; k <= 6; ++k) {  // heading -60 .. +60 deg in 10 deg steps (0.6 rad/s, 0.3 s per ping)
        const float h = static_cast<float>(k) * 10.0f * core::k_deg_to_rad;
        const float r = face ? face_echo(s.sx(h), s.sy(h), h, 0.20f) : point_echo(s.sx(h), s.sy(h), h, 0.21f, 0.03f);
        t += 300000u;
        const perception::sonar_place pl =
            sp.add(0u, std::isfinite(r) ? r + noise(0.002f) : NAN, s.sx(h), s.sy(h), h, t);
        if (pl.placed) {
            ++placed;
            *last_x = pl.x_m;
            *last_y = pl.y_m;
            if (face) {
                assert(std::fabs(pl.x_m - 0.20f) < 0.012f);  // on the face
            } else {
                assert(std::hypot(pl.x_m - 0.21f, pl.y_m - 0.03f) < 0.02f);  // at the corner
            }
        }
    }
    return placed;
}

void test_sonar() {
    float x = 0.0f;
    float y = 0.0f;
    const int pf = run_rotation(true, &x, &y);
    std::printf("sonar rotation past a face x=0.20: %d placed, last (%.3f, %.3f)\n", pf, x, y);
    assert(pf >= 2);
    const int pp = run_rotation(false, &x, &y);
    std::printf("sonar rotation past a corner (0.21, 0.03): %d placed, last (%.3f, %.3f)\n", pp, x, y);
    assert(pp >= 2);

    // Still robot facing an oblique face: never placed.
    {
        perception::sonar_placer sp;
        sp.reset();
        int placed = 0;
        for (int k = 0; k < 10; ++k) {
            const perception::sonar_place pl = sp.add(0u, 0.12f + noise(0.002f), 0.095f, 0.0f, 0.0f, 300000u * (k + 1u));
            placed += pl.placed ? 1 : 0;
        }
        std::printf("sonar still: %d placed\n", placed);
        assert(placed == 0);
    }
    // Driving straight (+x, 0.12 m/s, a ping every 0.15 s) toward a face turned 30 deg: never placed.
    {
        perception::sonar_placer sp;
        sp.reset();
        int placed = 0;
        const float nx = -std::cos(0.5236f);  // face normal toward the robot, 30 deg off its path
        const float ny = -std::sin(0.5236f);
        for (int k = 0; k < 8; ++k) {
            const float sx = 0.095f + 0.018f * static_cast<float>(k);
            const float d = -(nx * (0.30f - sx) + ny * 0.0f);  // plane through (0.30, 0)
            const perception::sonar_place pl = sp.add(0u, d + noise(0.002f), sx, 0.0f, 0.0f, 150000u * (k + 1u));
            placed += (pl.placed && d <= 0.15f) ? 1 : 0;
        }
        std::printf("sonar straight toward a 30 deg face: %d placed\n", placed);
        assert(placed == 0);
    }
}
}  // namespace

int main() {
    std::srand(7);
    test_wall_fix(0.31f, 0.46f, 0.0f, 0.0f, 0.0f);
    test_wall_fix(0.31f, 0.46f, 8.0f * core::k_deg_to_rad, 0.02f, -0.03f);
    test_wall_fix(0.31f, 0.46f, -15.0f * core::k_deg_to_rad, -0.04f, 0.03f);
    test_wall_fix(0.28f, 0.42f, 12.0f * core::k_deg_to_rad, 0.05f, 0.05f);
    test_sonar();
    std::printf("test_trial1_v2: all passed\n");
    return 0;
}
