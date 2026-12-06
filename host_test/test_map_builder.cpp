// Step 6a: map_builder + occupancy_grid on a simulated LiDAR in a Trial 1 field.
// World: the 1.22 x 2.44 m field (walls) with 10 cm cubes. The LiDAR (LDS-style: 250 rpm, 1 deg per point, 4 points
// per packet, ~22 packets per sector, packet time = its first point) sweeps while the robot stands, drives and spins.
// The map is compared with the truth: "false" = an occupied cell further than 1.5 cells from any cube or wall
// surface; a cube is "seen" when >= 3 occupied cells lie on it. Cases: standing; driving + spinning with deskew;
// the same without deskew; a 20 ms heading lag (IMU) with and without the turn-rate gate; false returns.
// PT_DUMP=<dir>: also writes map.csv / points.csv / path.csv in the telem_rx format for tools/map_view.py.
#include <cassert>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "map_builder.h"
#include "pose_history.h"
#include "telem.h"
#include "units.h"

using perabot::core::lidar_sector;
using perabot::core::pose;
using perabot::estimation::pose_history;
using perabot::perception::cell_state;
using perabot::perception::map_builder;
using perabot::perception::map_builder_params;

namespace {

constexpr float k_field_w = 1.22f;
constexpr float k_field_l = 2.44f;
constexpr float k_cell = 0.025f;
constexpr float k_cube = 0.10f;
constexpr float k_cubes[][2] = {{0.45f, 0.55f}, {0.85f, 0.85f}, {0.15f, 1.55f}, {0.75f, 1.40f}, {0.95f, 2.00f}};
constexpr int k_ncubes = 5;
constexpr float k_lidar_x = 0.010f;
constexpr float k_rpm = 250.0f;

uint32_t g_rng = 12345u;
float urand() {
    g_rng = g_rng * 1664525u + 1013904223u;
    return static_cast<float>(g_rng >> 8) / 16777216.0f;
}
float nrand() {  // ~N(0, 1)
    float s = 0.0f;
    for (int i = 0; i < 6; ++i) s += urand();
    return (s - 3.0f) * 1.41f;
}

// Distance along a ray (ox, oy, dir dx, dy) to a box [x0,x1]x[y0,y1]; -1 if missed.
float ray_box(float ox, float oy, float dx, float dy, float x0, float y0, float x1, float y1) {
    float tmin = 0.0f, tmax = 1e9f;
    const float o[2] = {ox, oy}, d[2] = {dx, dy}, lo[2] = {x0, y0}, hi[2] = {x1, y1};
    for (int k = 0; k < 2; ++k) {
        if (std::fabs(d[k]) < 1e-9f) {
            if (o[k] < lo[k] || o[k] > hi[k]) return -1.0f;
            continue;
        }
        float t1 = (lo[k] - o[k]) / d[k], t2 = (hi[k] - o[k]) / d[k];
        if (t1 > t2) std::swap(t1, t2);
        tmin = std::fmax(tmin, t1);
        tmax = std::fmin(tmax, t2);
        if (tmin > tmax) return -1.0f;
    }
    return tmin;
}

float cast(float ox, float oy, float a) {
    const float dx = std::cos(a), dy = std::sin(a);
    float best = 1e9f;
    // walls: the field's inside
    if (dx > 1e-9f) best = std::fmin(best, (k_field_w - ox) / dx);
    if (dx < -1e-9f) best = std::fmin(best, -ox / dx);
    if (dy > 1e-9f) best = std::fmin(best, (k_field_l - oy) / dy);
    if (dy < -1e-9f) best = std::fmin(best, -oy / dy);
    for (int i = 0; i < k_ncubes; ++i) {
        const float h = 0.5f * k_cube;
        const float t = ray_box(ox, oy, dx, dy, k_cubes[i][0] - h, k_cubes[i][1] - h, k_cubes[i][0] + h,
                                k_cubes[i][1] + h);
        if (t > 0.0f) best = std::fmin(best, t);
    }
    return best;
}

float dist_to_surface(float x, float y, int* cube_out) {
    float best = std::fmin(std::fmin(x, k_field_w - x), std::fmin(y, k_field_l - y));  // walls
    *cube_out = -1;
    for (int i = 0; i < k_ncubes; ++i) {
        const float h = 0.5f * k_cube;
        const float ddx = std::fmax(std::fabs(x - k_cubes[i][0]) - h, 0.0f);
        const float ddy = std::fmax(std::fabs(y - k_cubes[i][1]) - h, 0.0f);
        const float d = std::hypot(ddx, ddy);
        if (d < best) {
            best = d;
            *cube_out = i;
        }
    }
    return best;
}

// The robot's true motion: stand 1 s, drive 0.9 m north at 0.3 m/s, spin 360 deg at 2 rad/s, drive NE 1.8 s.
pose truth(double t) {
    pose p{};
    double x = 0.20, y = 0.20, yaw = perabot::core::k_half_pi, v = 0.0, w = 0.0;
    const double t1 = 1.0, t2 = 4.0, t3 = t2 + perabot::core::k_two_pi / 2.0, t4 = t3 + 1.8;
    if (t > t1) {
        const double d = std::fmin(t, t2) - t1;
        y += 0.3 * d;
        if (t < t2) v = 0.3;
    }
    if (t > t2) {
        const double d = std::fmin(t, t3) - t2;
        yaw += 2.0 * d;
        if (t < t3) w = 2.0;
    }
    if (t > t3) {
        const double d = std::fmin(t, t4) - t3;
        const double h = 60.0 * perabot::core::k_deg_to_rad;
        yaw = h;
        x += 0.3 * d * std::cos(h);
        y += 0.3 * d * std::sin(h);
        if (t < t4) v = 0.3;
    }
    p.x_m = static_cast<float>(x);
    p.y_m = static_cast<float>(y);
    p.angle_rad = perabot::core::wrap_angle_rad(static_cast<float>(yaw));
    p.speed_mps = static_cast<float>(v);
    p.turn_rate_radps = static_cast<float>(w);
    return p;
}
constexpr double k_t_end = 4.0 + 3.14159265 + 1.8;

struct result {
    int false_cells;
    int seen_cubes;
    int occupied;
    uint32_t used;
    uint32_t skipped_turning;
    float worst_false_m;
    float mean_dist_m;  // occupied cells' mean distance to the true surface: cube sharpness
};

struct sim_opts {
    bool moving = true;
    bool deskew = true;
    float imu_delay_s = 0.0f;
    float gate_radps = 1.0f;
    bool spurious = false;
    const char* dump = nullptr;
    // The sim's cubes stand up to 2 m away: the cases below test the mapping maths at the old 1.5 m reach;
    // the robot trusts only tuning::map_max_range_m (0.6 m since 6b-4), checked by its own case.
    float max_range_m = 1.5f;
    // The real LiDAR's packet stamps come this long before its points were measured (6b-2); map_builder adds it
    // back (tuning::lidar_point_time_offset_us). The sim stamps the same way so that correction is exact.
    float stamp_early_s = static_cast<float>(perabot::config::tuning::lidar_point_time_offset_us) * 1e-6f;
};

result run(const sim_opts& o) {
    map_builder mb;
    map_builder_params p{};
    p.lidar_x_m = k_lidar_x;
    p.lidar_y_m = 0.0f;
    p.deskew = o.deskew;
    p.max_turn_rate_radps = o.gate_radps;
    const bool ok = mb.init(0.0f, 0.0f, k_cell, 49u, 98u, true, p);
    assert(ok);
    perabot::perception::occupancy_params gp = mb.grid().params();
    gp.max_range_m = o.max_range_m;
    mb.grid().set_params(gp);
    static pose_history hist;
    hist.clear();
    const double t0 = 1.0;  // time base (no zero timestamps)
    const double deg_s = 1.0 / (k_rpm * 6.0);  // seconds per degree
    const double t_stop = o.moving ? k_t_end : 1.0;
    double t_pose = 0.0;
    int deg = 0;
    long rev = 0;
    std::FILE* fpts = nullptr;
    std::FILE* fpath = nullptr;
    if (o.dump != nullptr) {
        fpts = std::fopen((std::string(o.dump) + "/points.csv").c_str(), "w");
        fpath = std::fopen((std::string(o.dump) + "/path.csv").c_str(), "w");
        std::fprintf(fpts, "t_s,source,seq,count,sector_seq,reserved,t_us");
        for (int i = 0; i < 10; ++i) std::fprintf(fpts, ",x%d,y%d", i, i);
        std::fprintf(fpts, "\n");
        std::fprintf(fpath, "t_s,source,seq,step,phase,limit,t_step_us,x_m,y_m,yaw_rad,cross_track_m,remaining_m,"
                            "vx_mps,omega_radps,carrot_x_m,carrot_y_m,speed_limit_mps\n");
    }
    int seq = 0;
    while (true) {
        lidar_sector s{};
        s.rpm = k_rpm;
        double t_last = 0.0;
        for (int pk = 0; pk < 22; ++pk) {
            const double t_pk = static_cast<double>(rev * 360 + deg) * deg_s;
            const double stamp = t0 + t_pk - o.stamp_early_s;
            if (pk == 0) s.start_time_us = static_cast<uint64_t>(stamp * 1e6);
            s.packet_time_us[s.packet_count++] = static_cast<uint64_t>(stamp * 1e6);
            for (int k = 0; k < 4; ++k) {
                const double t = static_cast<double>(rev * 360 + deg) * deg_s;
                const pose tp = truth(std::fmin(t, t_stop));
                const float a_rel = static_cast<float>(deg) * perabot::core::k_deg_to_rad;
                const float lx = tp.x_m + k_lidar_x * std::cos(tp.angle_rad);
                const float ly = tp.y_m + k_lidar_x * std::sin(tp.angle_rad);
                float r = cast(lx, ly, tp.angle_rad + a_rel) + 0.005f * nrand();
                if (o.spurious && urand() < 0.01f) r = 0.2f + 1.2f * urand();  // reflections / glitches
                const uint16_t i = s.point_count++;
                s.range_m[i] = r;
                s.angle_rad[i] = perabot::core::wrap_angle_rad(a_rel);
                s.flags[i] = (r >= 0.15f && r <= 6.0f) ? 0x01u : 0x00u;
                t_last = t;
                if (++deg == 360) {
                    deg = 0;
                    ++rev;
                }
            }
        }
        s.end_time_us = static_cast<uint64_t>((t0 + t_last - o.stamp_early_s) * 1e6);
        // CTRL poses (200 Hz) up to the sector's end; heading delayed like a late IMU.
        while (t_pose <= t_last + 0.005) {
            pose e = truth(std::fmin(t_pose, t_stop));
            const pose lag = truth(std::fmin(std::fmax(t_pose - o.imu_delay_s, 0.0), t_stop));
            e.angle_rad = lag.angle_rad;
            e.timestamp_us = static_cast<uint64_t>((t0 + t_pose) * 1e6);
            hist.push(e);
            if (fpath != nullptr && static_cast<long>(t_pose * 200.0 + 0.5) % 4 == 0) {
                std::fprintf(fpath, "%.4f,CTRL,0,1,1,0,0,%.4f,%.4f,%.4f,0,0,0,0,0,0,0\n", t_pose, e.x_m, e.y_m,
                             e.angle_rad);
            }
            t_pose += 0.005;
        }
        mb.add_sector(s, hist);
        if (fpts != nullptr) {
            const float* px = nullptr;
            const float* py = nullptr;
            const size_t n = mb.last_points(px, py);
            for (size_t b = 0; b < n; b += 10) {
                std::fprintf(fpts, "%.4f,PERCEPT,%d,%d,%d,0,0", t_last, ++seq, static_cast<int>(std::fmin(10, n - b)),
                             static_cast<int>(mb.stats().sectors & 0xFF));
                for (size_t k = 0; k < 10; ++k) {
                    const bool v = b + k < n;
                    std::fprintf(fpts, ",%d,%d", v ? static_cast<int>(px[b + k] * 1000) : 0,
                                 v ? static_cast<int>(py[b + k] * 1000) : 0);
                }
                std::fprintf(fpts, "\n");
            }
        }
        if (t_last > (o.moving ? k_t_end + 0.3 : 2.0)) break;
    }
    if (fpts != nullptr) std::fclose(fpts);
    if (fpath != nullptr) std::fclose(fpath);

    result r{};
    int hits_per_cube[k_ncubes] = {};
    const auto& g = mb.grid();
    for (int row = 1; row < g.rows() - 1; ++row) {
        for (int col = 1; col < g.cols() - 1; ++col) {
            if (g.state(col, row) != cell_state::cell_occupied) continue;
            ++r.occupied;
            const float cx = (col + 0.5f) * k_cell, cy = (row + 0.5f) * k_cell;
            int cube = -1;
            const float d = dist_to_surface(cx, cy, &cube);
            r.mean_dist_m += d;
            if (d > 1.5f * k_cell) {
                ++r.false_cells;
                r.worst_false_m = std::fmax(r.worst_false_m, d);
            } else if (cube >= 0) {
                ++hits_per_cube[cube];
            }
        }
    }
    for (int i = 0; i < k_ncubes; ++i) r.seen_cubes += (hits_per_cube[i] >= 3) ? 1 : 0;
    if (r.occupied > 0) r.mean_dist_m /= static_cast<float>(r.occupied);
    r.used = mb.stats().points_used;
    r.skipped_turning = mb.stats().points_turning;

    if (o.dump != nullptr) {
        perabot::core::map_snapshot snap{};
        mb.grid().snapshot(snap, 0u);
        std::FILE* f = std::fopen((std::string(o.dump) + "/map.csv").c_str(), "w");
        std::fprintf(f, "t_s,source,seq,row,cols,rows,seq,origin_x_mm,origin_y_mm,cell_mm,reserved");
        for (int i = 0; i < 17; ++i) std::fprintf(f, ",w%d", i);
        std::fprintf(f, "\n");
        for (uint16_t row = 0; row < snap.rows; ++row) {
            perabot::core::telem_map_row mr{};
            perabot::core::telem_fill_map_row(snap, row, mr);
            std::fprintf(f, "%.3f,PERCEPT,%u,%u,%u,%u,%u,%d,%d,%u,0", k_t_end, row, mr.row, mr.cols, mr.rows,
                         static_cast<unsigned>(mr.seq), mr.origin_x_mm, mr.origin_y_mm, mr.cell_mm);
            for (int i = 0; i < 17; ++i) std::fprintf(f, ",%u", mr.cells[i]);
            std::fprintf(f, "\n");
        }
        std::fclose(f);
    }
    return r;
}

void report(const char* name, const result& r) {
    std::printf("  %-32s false %2d (worst %4.1f cm)  cubes %d/%d  occupied %3d  mean off surface %4.1f mm  "
                "points %5u  skipped turning %4u\n",
                name, r.false_cells, r.worst_false_m * 100.0f, r.seen_cubes, k_ncubes, r.occupied,
                r.mean_dist_m * 1000.0f, r.used, r.skipped_turning);
    std::fflush(stdout);
}

}  // namespace

int main() {
    // Latch (tuning::map_latch_occupied, Trial 1 cubes are fixed): once occupied, rays through it do not clear it.
    {
        perabot::perception::occupancy_grid g;
        assert(g.init(0.0f, 0.0f, k_cell, 40u, 40u, false));
        assert(g.params().latch_occupied);
        g.add_ray(0.0125f, 0.5f, 0.5f, 0.5f);
        g.add_ray(0.0125f, 0.5f, 0.5f, 0.5f);
        int c = 0, rr = 0;
        assert(g.world_to_cell(0.5f, 0.5f, c, rr) && g.state(c, rr) == cell_state::cell_occupied);
        for (int i = 0; i < 40; ++i) g.add_ray(0.0125f, 0.5f, 0.9f, 0.5f);
        assert(g.state(c, rr) == cell_state::cell_occupied);
        g.add_ray(0.0125f, 0.4f, 0.5f, 0.4f);  // one return: below occupied, so it still fades
        for (int i = 0; i < 6; ++i) g.add_ray(0.0125f, 0.4f, 0.9f, 0.4f);
        assert(g.world_to_cell(0.5f, 0.4f, c, rr) && g.state(c, rr) == cell_state::cell_free);
    }
    // Unit checks on occupancy_grid: one return is not a cube; two are; clear rays fade a false one.
    {
        perabot::perception::occupancy_grid g;
        assert(g.init(0.0f, 0.0f, k_cell, 40u, 40u, false));
        perabot::perception::occupancy_params np = g.params();
        np.latch_occupied = false;  // these checks are about fading; the latch is checked below
        g.set_params(np);
        g.add_ray(0.0125f, 0.5f, 0.5f, 0.5f);
        int c = 0, rr = 0;
        assert(g.world_to_cell(0.5f, 0.5f, c, rr));
        assert(g.state(c, rr) == cell_state::cell_unknown);  // 1 return: not yet
        assert(g.state(5, rr) == cell_state::cell_free);     // the ray before it
        g.add_ray(0.0125f, 0.5f, 0.5f, 0.5f);
        assert(g.state(c, rr) == cell_state::cell_occupied);  // 2 returns
        for (int i = 0; i < 40; ++i) g.add_ray(0.0125f, 0.5f, 0.9f, 0.5f);  // seen through 40 times
        assert(g.state(c, rr) == cell_state::cell_free);
        // a ray ending just past a cube edge does not clear the cube's cells (ray_keep)
        // (within map_max_range_m: 0.5 m since Trial 1 v2)
        g.add_ray(0.0125f, 0.2f, 0.45f, 0.2f);
        g.add_ray(0.0125f, 0.2f, 0.45f, 0.2f);
        assert(g.world_to_cell(0.45f, 0.2f, c, rr) && g.state(c, rr) == cell_state::cell_occupied);
        g.add_ray(0.0125f, 0.2f, 0.47f, 0.2f);
        assert(g.state(c, rr) == cell_state::cell_occupied);
    }

    sim_opts still{};
    still.moving = false;
    const result a = run(still);
    report("standing still", a);

    sim_opts mv{};
    const char* dump = std::getenv("PT_DUMP");
    mv.dump = dump;
    const result b = run(mv);
    report("drive + spin, deskew", b);

    sim_opts nd = mv;
    nd.dump = nullptr;
    nd.deskew = false;
    nd.gate_radps = 100.0f;
    const result c = run(nd);
    report("drive + spin, NO deskew", c);

    sim_opts ng{};
    ng.gate_radps = 100.0f;
    const result g0 = run(ng);
    report("spin mapped (no lag, no gate)", g0);

    sim_opts d20{};
    d20.imu_delay_s = 0.020f;
    d20.gate_radps = 100.0f;
    const result d = run(d20);
    report("20 ms heading lag, no gate", d);

    sim_opts d20g{};
    d20g.imu_delay_s = 0.020f;
    const result e = run(d20g);
    report("20 ms heading lag, gate 1 rad/s", e);

    sim_opts sp{};
    sp.spurious = true;
    const result f = run(sp);
    report("1 % false returns", f);

    sim_opts rr{};
    rr.spurious = true;
    rr.max_range_m = perabot::config::tuning::map_max_range_m;
    const result g = run(rr);
    report("robot range (tuning), 1 % false", g);

    assert(a.false_cells == 0 && a.seen_cubes >= 2);
    assert(b.false_cells == 0 && b.seen_cubes == k_ncubes);
    assert(e.false_cells == 0 && e.seen_cubes == k_ncubes);
    assert(f.false_cells == 0 && f.seen_cubes == k_ncubes);
    assert(g0.false_cells == 0 && g0.mean_dist_m < 0.012f);
    assert(b.mean_dist_m < 0.012f && e.mean_dist_m < 0.012f);
    assert(g.false_cells == 0 && g.mean_dist_m < 0.012f);  // short reach: fewer cubes, never false ones
    std::printf("test_map_builder passed\n");
    return 0;
}
