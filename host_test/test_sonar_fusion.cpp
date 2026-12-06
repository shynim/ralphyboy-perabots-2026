// Ultrasonic spike filter + LiDAR/sonar fusion (perception/sonar_fusion).
#include <cassert>
#include <cmath>
#include <cstdio>

#include "occupancy_grid.h"
#include "sonar_fusion.h"
#include "types.h"

using namespace perabot;
using perception::cell_state;
using perception::sonar_fuse_result;

namespace {

perception::occupancy_grid s_grid;

void fresh_grid() {
    // 1 x 1 m, 2.5 cm cells, border walls fixed (cells outside the field like the Trial 1 map).
    const bool ok = s_grid.init(-0.025f, -0.025f, 0.025f, 42u, 42u, true);
    assert(ok);
}

void lidar_clear(float sx, float sy, float px, float py, int times) {
    for (int i = 0; i < times; ++i) s_grid.add_ray(sx, sy, px, py);
}

}  // namespace

int main() {
    // ---- filter: three agreeing echoes confirm; a spike restarts; motion along the beam is allowed for
    {
        perception::sonar_filter f;
        f.reset();
        assert(!f.update(0, 0.40f, 0.0f, 0.0f, 0.0f).confirmed);
        assert(!f.update(0, 0.41f, 0.0f, 0.0f, 0.0f).confirmed);
        assert(f.update(0, 0.40f, 0.0f, 0.0f, 0.0f).confirmed);
        assert(!f.update(0, 0.12f, 0.0f, 0.0f, 0.0f).confirmed);  // spike
        assert(!f.update(0, 0.40f, 0.0f, 0.0f, 0.0f).confirmed);  // restarts
        // Driving at a wall 2 cm per ping: the range drops 2 cm per ping and still agrees.
        f.reset();
        float x = 0.0f;
        int confirmed = 0;
        for (int i = 0; i < 6; ++i, x += 0.02f) confirmed += f.update(0, 0.50f - x, x, 0.0f, 0.0f).confirmed ? 1 : 0;
        assert(confirmed == 4);
        // The same drop while standing still is not agreement.
        f.reset();
        confirmed = 0;
        for (int i = 0; i < 6; ++i) confirmed += f.update(0, 0.50f - 0.05f * i, 0.0f, 0.0f, 0.0f).confirmed ? 1 : 0;
        assert(confirmed == 0);
        // No echo restarts; a turn between pings restarts; sensors are independent.
        f.reset();
        (void)f.update(1, 0.3f, 0, 0, 0);
        (void)f.update(1, 0.3f, 0, 0, 0);
        (void)f.update(1, NAN, 0, 0, 0);
        assert(!f.update(1, 0.3f, 0, 0, 0).confirmed);
        f.reset();
        (void)f.update(2, 0.3f, 0, 0, 0.0f);
        (void)f.update(2, 0.3f, 0, 0, 0.2f);
        assert(!f.update(2, 0.3f, 0, 0, 0.4f).confirmed);
        (void)f.update(3, 0.3f, 0, 0, 0);
        (void)f.update(4, 0.3f, 0, 0, 0);
        (void)f.update(3, 0.3f, 0, 0, 0);
        assert(!f.update(4, 0.9f, 0, 0, 0).confirmed);
        assert(f.update(3, 0.3f, 0, 0, 0).confirmed);
        std::printf("filter: ok\n");
    }

    // ---- fusion
    int c = 0;
    int r = 0;
    {
        // Open floor, nothing seen: placed on the axis.
        fresh_grid();
        const auto res = perception::fuse_sonar_echo(s_grid, 0.3f, 0.5f, 0.0f, 0.2f, 0.26f, 5);
        assert(res == sonar_fuse_result::placed);
        assert(s_grid.world_to_cell(0.5f, 0.5f, c, r));
        assert(s_grid.state(c, r) == cell_state::cell_occupied);
        std::printf("fusion open floor: placed on axis\n");
    }
    {
        // A wall on the arc explains the echo: nothing added in front of it.
        fresh_grid();
        const auto res = perception::fuse_sonar_echo(s_grid, 0.5f, 0.2f, -1.5708f, 0.2f, 0.26f, 5);
        assert(res == sonar_fuse_result::wall);
        assert(s_grid.world_to_cell(0.5f, 0.0125f, c, r));
        assert(s_grid.state(c, r) != cell_state::cell_occupied);
        std::printf("fusion wall: dropped\n");
    }
    {
        // A cube 10 deg off the axis, already in the map from the LiDAR: the echo goes onto it, not the axis.
        fresh_grid();
        const float a = 10.0f * 0.01745f;
        const float ox = 0.3f + 0.3f * std::cos(a);
        const float oy = 0.5f + 0.3f * std::sin(a);
        for (int i = 0; i < 3; ++i) s_grid.add_ray(0.3f, 0.5f, ox, oy);
        int oc = 0;
        int orow = 0;
        assert(s_grid.world_to_cell(ox, oy, oc, orow));
        const int16_t before = s_grid.evidence(oc, orow);
        const auto res = perception::fuse_sonar_echo(s_grid, 0.3f, 0.5f, 0.0f, 0.3f, 0.26f, 2);
        assert(res == sonar_fuse_result::reinforced);
        assert(s_grid.evidence(oc, orow) == before + 2);
        assert(s_grid.world_to_cell(0.6f, 0.5f, c, r));
        assert(s_grid.state(c, r) != cell_state::cell_occupied);
        std::printf("fusion: echo joins the LiDAR's cube 10 deg off axis\n");
    }
    {
        // The LiDAR saw through the axis cells: the echo goes to the edge of the beam that it has not seen through.
        fresh_grid();
        for (float dy = -0.06f; dy <= 0.061f; dy += 0.0125f) lidar_clear(0.3f, 0.5f, 0.8f, 0.5f + dy, 4);
        const auto res = perception::fuse_sonar_echo(s_grid, 0.3f, 0.5f, 0.0f, 0.3f, 0.30f, 5);
        assert(res == sonar_fuse_result::placed);
        // Every arc cell seen free: dropped.
        fresh_grid();
        for (float dy = -0.2f; dy <= 0.201f; dy += 0.0125f) lidar_clear(0.3f, 0.5f, 0.9f, 0.5f + dy, 4);
        const auto res2 = perception::fuse_sonar_echo(s_grid, 0.3f, 0.5f, 0.0f, 0.3f, 0.26f, 5);
        assert(res2 == sonar_fuse_result::lidar_free);
        std::printf("fusion: LiDAR-free axis -> beam edge; all free -> dropped\n");
    }
    {
        // Beside: an occupied cell just past the arc (a cube's back corner) pulls the echo next to it.
        fresh_grid();
        s_grid.add_point_hit(0.625f, 0.6f, 5);  // occupied, 1 cell beyond the arc at ~0.33 m
        const auto res = perception::fuse_sonar_echo(s_grid, 0.3f, 0.5f, 0.0f, 0.3f, 0.30f, 5);
        assert(res == sonar_fuse_result::beside || res == sonar_fuse_result::reinforced);
        std::printf("fusion: beside an occupied cell (%d)\n", static_cast<int>(res));
    }
    {
        // Near confirmed echoes count like the LiDAR (cube completion grows them); far ones stay unconfirmed (3).
        // The source layer tells LiDAR (1), sonar (2) and both (3) apart.
        fresh_grid();
        (void)perception::fuse_sonar_echo(s_grid, 0.3f, 0.5f, 0.0f, 0.2f, 0.26f, 5, true);    // near -> (0.5, 0.5)
        (void)perception::fuse_sonar_echo(s_grid, 0.3f, 0.2f, 0.0f, 0.45f, 0.26f, 5, false);  // far  -> (0.75, 0.2)
        for (int i = 0; i < 3; ++i) s_grid.add_ray(0.3f, 0.8f, 0.6f, 0.8f);                   // LiDAR -> (0.6, 0.8)
        (void)perception::fuse_sonar_echo(s_grid, 0.4f, 0.8f, 0.0f, 0.2f, 0.26f, 5, true);    // + sonar on it
        static core::map_snapshot snap;
        s_grid.snapshot(snap, 1u, true);
        static uint8_t src[42 * 42];
        s_grid.source_cells(src);
        int nc = 0;
        int nr = 0;
        assert(s_grid.world_to_cell(0.5f, 0.5f, nc, nr));
        assert(snap.grid[nr * 42 + nc] == 2u && src[nr * 42 + nc] == 2u);
        assert(s_grid.world_to_cell(0.75f, 0.2f, nc, nr));
        assert(snap.grid[nr * 42 + nc] == 3u && src[nr * 42 + nc] == 2u);
        assert(s_grid.world_to_cell(0.6f, 0.8f, nc, nr));
        assert(snap.grid[nr * 42 + nc] == 2u && src[nr * 42 + nc] == 3u);
        assert(src[0] == 0u);  // fixed wall: not a sensor find
        std::printf("near sonar cells count like LiDAR; source layer LiDAR / sonar / both\n");
    }
    std::printf("test_sonar_fusion: all passed\n");
    return 0;
}
