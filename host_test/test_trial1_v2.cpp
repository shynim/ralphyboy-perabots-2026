// Trial 1 v2 perception on the host: the start wall fix (wall_fix) and the ultrasonic placer (sonar_placer).
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "astar.h"
#include "map_builder.h"
#include "pose_history.h"
#include "occupancy.h"
#include "sonar_grow.h"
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
// ---- keep-away: a 1 x 1 m box of unknown, a box A at (0.40..0.50, 0.55..0.65) right beside the straight line from
// (0.15, 0.15) to (0.85, 0.90), box B far right. Without keep-away the path brushes A's margin; with it, it keeps off.
float path_min_clear(const core::map_snapshot& raw, const float* x, const float* y, uint16_t n) {
    float lo = 1e9f;
    for (uint16_t i = 0u; i < n; ++i) lo = std::fmin(lo, planning::obstacle_clearance_m(raw, x[i], y[i], 0.5f));
    return lo;
}

void test_keep_away() {
    static core::map_snapshot raw{};
    static core::map_snapshot inf{};
    static uint8_t clear[config::tuning::max_grid_cells];
    raw.cols = 40u;
    raw.rows = 40u;
    raw.cell_size_m = 0.025f;
    raw.origin_x_m = 0.0f;
    raw.origin_y_m = 0.0f;
    for (int r = 0; r < 40; ++r) {
        for (int c = 0; c < 40; ++c) {
            const float x = (c + 0.5f) * 0.025f;
            const float y = (r + 0.5f) * 0.025f;
            const bool border = c == 0 || r == 0 || c == 39 || r == 39;
            const bool a = x > 0.40f && x < 0.50f && y > 0.55f && y < 0.65f;
            const bool b = x > 0.80f && x < 0.90f && y > 0.30f && y < 0.40f;
            raw.grid[r * 40 + c] = (border || a || b) ? 2u : 0u;  // everything else unknown
        }
    }
    static core::map_snapshot boxes{};  // the boxes alone, to measure the path against
    boxes = raw;
    for (int r = 0; r < 40; ++r) {
        for (int c = 0; c < 40; ++c) {
            if (c == 0 || r == 0 || c == 39 || r == 39) boxes.grid[r * 40 + c] = 0u;
        }
    }
    perception::inflate_occupancy(raw, inf, 0.070f);
    planning::compute_clearance(inf, clear);
    const planning::keep_away keep{clear, 0.08f, 3.0f};
    static float ox[300];
    static float oy[300];
    float res[2];
    for (int k = 0; k < 2; ++k) {
        const planning::keep_away* kp = (k == 1) ? &keep : nullptr;
        const planning::astar_result a = planning::plan_astar_bounded(inf, 0.15f, 0.15f, 0.62f, 0.90f, 8000u, 0.05f, kp);
        assert(a.found);
        const uint16_t n = planning::smooth_path(inf, a.path_x, a.path_y, a.path_len, 0.025f, ox, oy, 256u, nullptr, kp);
        res[k] = path_min_clear(boxes, ox, oy, n);
        if (std::getenv("KEEP_DUMP")) for (uint16_t i = 0u; i < n; i += 4u) std::printf("  %.3f %.3f\n", ox[i], oy[i]);
        std::printf("keep-away %s: %u A* cells, %u pts, closest to a box %.1f cm\n", k ? "on " : "off", a.path_len, n,
                    res[k] * 100.0f);
    }
    assert(res[0] < 0.09f);   // the shortest path hugs A's margin
    assert(res[1] > 0.10f && res[1] > res[0] + 0.04f);  // keep-away: through the open middle (goal 12 cm from A)
}
// ---- LiDAR noise filter: a still robot at (0.5, 0.5) facing +x sees a face 0.30 m ahead across -10..+10 deg, and
// one ghost beam at +40 deg, 0.25 m, every turn (beams 1 deg apart, invalid elsewhere). The face is mapped, the
// ghost is not; a 2-beam ghost is not either.
void test_noise_filter() {
    static perception::map_builder mb;
    static estimation::pose_history hist;
    perception::map_builder_params prm{};
    prm.deskew = false;
    assert(mb.init(0.0f, 0.0f, 0.025f, 40u, 40u, true, prm));
    static core::lidar_sector sec{};
    for (int turn = 0; turn < 12; ++turn) {
        const uint64_t t = 100000u + static_cast<uint64_t>(turn) * 240000u;
        core::pose p{};
        p.timestamp_us = t;
        p.x_m = 0.5f;
        p.y_m = 0.5f;
        hist.push(p);
        sec = core::lidar_sector{};
        sec.start_time_us = t - 1000u;
        sec.end_time_us = t;
        sec.rpm = 250.0f;
        sec.point_count = 0u;
        for (int d = -20; d <= 50; ++d) {  // one sector of 71 beams
            const size_t i = sec.point_count++;
            sec.angle_rad[i] = static_cast<float>(d) * core::k_deg_to_rad;
            sec.range_m[i] = 0.0f;
            sec.flags[i] = 0u;
            if (d >= -10 && d <= 10) {
                sec.range_m[i] = (0.30f - 0.007f) / std::cos(sec.angle_rad[i]);  // face x = 0.80 (LiDAR 7 mm ahead)
                sec.flags[i] = 1u;
            }
            if (d == 40) { sec.range_m[i] = 0.25f; sec.flags[i] = 1u; }                       // lone ghost
            if (d == 30 || d == 31) { sec.range_m[i] = 0.20f + 0.005f * (d - 30); sec.flags[i] = 1u; }  // 2-beam ghost
        }
        (void)mb.add_sector(sec, hist);
    }
    auto occ = [&](float x, float y) {
        int c = 0;
        int r = 0;
        assert(mb.grid().world_to_cell(x, y, c, r));
        return mb.grid().state(c, r) == perception::cell_state::cell_occupied;
    };
    const bool face = occ(0.80f, 0.50f) && occ(0.80f, 0.53f) && occ(0.80f, 0.47f);
    const float gx = 0.507f + 0.25f * std::cos(0.698f);
    const float gy = 0.5f + 0.25f * std::sin(0.698f);
    const float hx = 0.507f + 0.20f * std::cos(0.524f);
    const float hy = 0.5f + 0.20f * std::sin(0.524f);
    std::printf("noise filter: face mapped %d, lone ghost mapped %d, 2-beam ghost mapped %d, dropped %u\n", face,
                occ(gx, gy), occ(hx, hy), mb.stats().points_lone);
    assert(face && !occ(gx, gy) && !occ(hx, hy));
}
// ---- sonar growth: a box x 0.40..0.50, y 0.50..0.60; the LiDAR saw only its front face (the row y 0.50..0.525).
// The robot drives +y past it at x = 0.30; the R sonar (axis +x) hears the box's left face x = 0.40 (or its
// corner). The face grows up along x = 0.40, at most 5 cm past the sensed cells; an echo with no obstacle nearby
// grows nothing; a wall echo is ignored.
void test_sonar_grow() {
    static perception::occupancy_grid g;
    assert(g.init(0.0f, 0.0f, 0.025f, 40u, 48u, true));
    for (int k = 0; k < 4; ++k) {
        for (int n = 0; n < 3; ++n) g.add_ray(0.45f, 0.30f, 0.4125f + 0.025f * k, 0.5125f);  // LiDAR returns
    }
    perception::sonar_grow_params p{};
    p.field_w_m = 1.0f;
    p.field_l_m = 1.2f;
    int grew = 0;
    for (int k = 0; k <= 30; ++k) {
        const float sy = 0.40f + 0.01f * static_cast<float>(k);
        const float sx = 0.35f;
        float r = NAN;
        if (sy >= 0.50f && sy <= 0.60f) {
            r = 0.40f - sx;  // the face, square on
        } else {
            const float cy = (sy < 0.50f) ? 0.50f : 0.60f;  // the nearer corner, if in the cone
            if (std::fabs(std::atan2(cy - sy, 0.40f - sx)) <= 0.733f) r = std::hypot(0.40f - sx, cy - sy);
        }
        if (!std::isfinite(r)) continue;
        for (int rep = 0; rep < 2; ++rep) {  // 2 pings per step
            const perception::sonar_grow_result gr = perception::grow_from_echo(g, sx, sy, 0.0f, r, p);
            grew += gr.cells > 0u ? 1 : 0;
        }
    }
    int grown = 0;
    int bad = 0;
    for (int r = 0; r < 48; ++r) {
        for (int c = 0; c < 40; ++c) {
            if (g.state(c, r) != perception::cell_state::cell_occupied || g.fixed(c, r) || g.sensed(c, r)) continue;
            ++grown;
            const float x = (c + 0.5f) * 0.025f;
            const float y = (r + 0.5f) * 0.025f;
            if (x < 0.40f || x > 0.425f || y < 0.525f || y > 0.525f + 0.05f + 0.0125f) ++bad;
            if (std::getenv("GROW_DUMP")) std::printf("  grown (%.4f, %.4f)\n", x, y);
        }
    }
    std::printf("sonar grow: %d echoes grew, %d cells grown along the side face, %d out of place\n", grew, grown, bad);
    assert(grown >= 1 && grown <= 3 && bad == 0);

    // No obstacle near: an echo grows nothing. A wall at the echo's distance: ignored.
    static perception::occupancy_grid e;
    assert(e.init(0.0f, 0.0f, 0.025f, 40u, 48u, true));
    const perception::sonar_grow_result a = perception::grow_from_echo(e, 0.5f, 0.5f, 0.0f, 0.10f, p);
    const perception::sonar_grow_result w = perception::grow_from_echo(g, 0.10f, 0.80f, core::k_pi, 0.10f, p);
    std::printf("sonar grow: empty map anchored %d cells %u; wall echo wall %d\n", a.anchored, a.cells, w.wall);
    assert(!a.anchored && a.cells == 0u && w.wall);
}
}  // namespace

int main() {
    std::srand(7);
    test_wall_fix(0.31f, 0.46f, 0.0f, 0.0f, 0.0f);
    test_wall_fix(0.31f, 0.46f, 8.0f * core::k_deg_to_rad, 0.02f, -0.03f);
    test_wall_fix(0.31f, 0.46f, -15.0f * core::k_deg_to_rad, -0.04f, 0.03f);
    test_wall_fix(0.28f, 0.42f, 12.0f * core::k_deg_to_rad, 0.05f, 0.05f);
    test_sonar();
    test_keep_away();
    test_noise_filter();
    test_sonar_grow();
    std::printf("test_trial1_v2: all passed\n");
    return 0;
}
