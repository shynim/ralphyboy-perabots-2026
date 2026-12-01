from pathlib import Path

TEST_ASTAR_CPP = """#include <cassert>
#include <cmath>
#include <iostream>

#include "astar.h"
#include "occupancy.h"
#include "tuning.h"
#include "types.h"

namespace {

void block_world_rect(perabot::core::map_snapshot& map,
                      float x_min,
                      float y_min,
                      float x_max,
                      float y_max) {
    if (map.cell_size_m <= 0.0f || map.cols == 0u || map.rows == 0u) {
        return;
    }
    for (uint8_t r = 0u; r < map.rows; ++r) {
        for (uint8_t c = 0u; c < map.cols; ++c) {
            const float cx = map.origin_x_m + (static_cast<float>(c) + 0.5f) * map.cell_size_m;
            const float cy = map.origin_y_m + (static_cast<float>(r) + 0.5f) * map.cell_size_m;
            if (cx >= x_min && cx <= x_max && cy >= y_min && cy <= y_max) {
                const size_t idx = static_cast<size_t>(r) * static_cast<size_t>(map.cols) +
                                   static_cast<size_t>(c);
                map.grid[idx] = static_cast<uint8_t>(perabot::perception::cell_state::cell_occupied);
            }
        }
    }
}

bool is_world_occupied(const perabot::core::map_snapshot& map, float x_m, float y_m) {
    if (map.cell_size_m <= 0.0f || map.cols == 0u || map.rows == 0u) {
        return true;
    }
    const int c = static_cast<int>(std::floor((x_m - map.origin_x_m) / map.cell_size_m));
    const int r = static_cast<int>(std::floor((y_m - map.origin_y_m) / map.cell_size_m));
    if (c < 0 || r < 0 || c >= static_cast<int>(map.cols) || r >= static_cast<int>(map.rows)) {
        return true;
    }
    const size_t idx = static_cast<size_t>(r) * static_cast<size_t>(map.cols) + static_cast<size_t>(c);
    return map.grid[idx] == static_cast<uint8_t>(perabot::perception::cell_state::cell_occupied);
}

}  // namespace

int main() {
    using namespace perabot::core;
    using namespace perabot::perception;
    using namespace perabot::planning;

    // 1. Open arena path check
    map_snapshot raw_open{};
    init_occupancy(raw_open, 0.0f, 0.0f, 0.025f, 49u, 98u);

    map_snapshot inflated_open{};
    inflate_occupancy(raw_open, inflated_open, 0.090f);

    const astar_result open_res =
        plan_astar_bounded(inflated_open, 0.60f, 0.20f, 0.60f, 1.20f, 8000u);
    assert(open_res.found);
    assert(!open_res.exhausted_budget);
    assert(open_res.path_len > 4u);
    assert(std::hypot(open_res.path_x[0] - 0.60f, open_res.path_y[0] - 0.20f) < 0.05f);
    assert(std::hypot(open_res.path_x[open_res.path_len - 1u] - 0.60f,
                      open_res.path_y[open_res.path_len - 1u] - 1.20f) < 0.05f);

    // 2. Obstacle detour check
    map_snapshot raw_obs = raw_open;
    block_world_rect(raw_obs, 0.45f, 0.65f, 0.75f, 0.75f);

    map_snapshot inflated_obs{};
    inflate_occupancy(raw_obs, inflated_obs, 0.090f);

    const astar_result detour_res =
        plan_astar_bounded(inflated_obs, 0.60f, 0.20f, 0.60f, 1.20f, 15000u);
    assert(detour_res.found);
    assert(!detour_res.exhausted_budget);
    assert(detour_res.path_len > 4u);
    for (uint16_t i = 0u; i < detour_res.path_len; ++i) {
        assert(!is_world_occupied(inflated_obs, detour_res.path_x[i], detour_res.path_y[i]));
    }

    // 3. Node budget exhaustion check
    const astar_result budget_res =
        plan_astar_bounded(inflated_open, 0.60f, 0.20f, 0.60f, 2.20f, 2u);
    assert(!budget_res.found);
    assert(budget_res.exhausted_budget);

    // 4. Gap fallback check
    pose p{};
    p.x_m = 0.60f;
    p.y_m = 0.20f;
    p.angle_rad = 0.0f;

    obstacle_summary obs{};
    obs.status = sample_status::ok;
    for (size_t i = 0u; i < 8u; ++i) {
        obs.sector_valid[i] = true;
        obs.sector_min_range_m[i] = 0.60f;
    }
    obs.sector_min_range_m[0] = 0.18f;
    obs.sector_min_range_m[1] = 1.20f;
    obs.min_front_range_m = 0.18f;

    sonar_sample sonars[5]{};
    float tx = 0.0f;
    float ty = 0.0f;
    plan_gap_fallback(p, obs, sonars, 1.60f, 0.20f, 0.15f, tx, ty);
    assert(std::isfinite(tx) && std::isfinite(ty));
    assert(std::fabs(std::hypot(tx - p.x_m, ty - p.y_m) - 0.15f) < 1e-4f);
    assert(ty > p.y_m);

    std::cout << "astar PC test PASSED\\n";
    return 0;
}
"""


def main() -> None:
    out = Path(__file__).resolve().parent / "host_test" / "test_astar.cpp"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(TEST_ASTAR_CPP.lstrip("\n"), encoding="utf-8", newline="\n")
    print(f"Wrote {out}")


if __name__ == "__main__":
    main()