#include "cube_complete.h"

#include <cmath>

#include "occupancy.h"
#include "tuning.h"

namespace perabot::perception {

namespace {

constexpr uint8_t k_occ = static_cast<uint8_t>(cell_state::cell_occupied);
constexpr uint8_t k_free = static_cast<uint8_t>(cell_state::cell_free);
constexpr uint16_t k_no_label = 0xFFFFu;

uint16_t s_label[config::tuning::max_grid_cells];
uint16_t s_queue[config::tuning::max_grid_cells];

struct box {
    int c0, c1, r0, r1;  // inclusive
};

// Free cells in the line of cells just outside one side of the box (outside the map counts as none).
int free_beside(const core::map_snapshot& m, const box& b, bool on_cols, bool low_side) {
    int n = 0;
    if (on_cols) {
        const int c = low_side ? b.c0 - 1 : b.c1 + 1;
        if (c < 0 || c >= static_cast<int>(m.cols)) return 0;
        for (int r = b.r0; r <= b.r1; ++r) n += (m.grid[r * m.cols + c] == k_free) ? 1 : 0;
    } else {
        const int r = low_side ? b.r0 - 1 : b.r1 + 1;
        if (r < 0 || r >= static_cast<int>(m.rows)) return 0;
        for (int c = b.c0; c <= b.c1; ++c) n += (m.grid[r * m.cols + c] == k_free) ? 1 : 0;
    }
    return n;
}

// Extends [lo, hi] to `need` cells toward the unseen side (fewer free cells beside it); clipped to [0, limit).
void grow_axis(int& lo, int& hi, int need, int free_low, int free_high, int limit) {
    const int add = need - (hi - lo + 1);
    if (add <= 0) return;
    if (free_low < free_high) {
        lo -= add;
    } else if (free_high < free_low) {
        hi += add;
    } else {
        lo -= add / 2;
        hi += add - add / 2;
    }
    if (lo < 0) lo = 0;
    if (hi > limit - 1) hi = limit - 1;
}

}  // namespace

cube_complete_stats complete_cubes(const core::map_snapshot& src, core::map_snapshot& out, float cube_size_m) noexcept {
    cube_complete_stats st{0u, 0u, 0u, false};
    out = src;
    const int cols = static_cast<int>(src.cols);
    const int rows = static_cast<int>(src.rows);
    const size_t total = static_cast<size_t>(cols) * static_cast<size_t>(rows);
    if (src.cell_size_m <= 0.0f || total == 0u || total > config::tuning::max_grid_cells || cube_size_m <= 0.0f) {
        return st;
    }
    // A cube spans size / cell cells when it lines up with the grid and one more when it does not.
    const int need = static_cast<int>(std::ceil(cube_size_m / src.cell_size_m - 1e-3f)) + 1;

    for (size_t i = 0u; i < total; ++i) s_label[i] = k_no_label;

    static const int dc[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    static const int dr[8] = {0, 0, 1, -1, 1, -1, 1, -1};
    for (size_t seed = 0u; seed < total; ++seed) {
        if (src.grid[seed] != k_occ || s_label[seed] != k_no_label) continue;
        if (st.clusters == k_no_label - 1u) {
            st.overflow = true;
            break;
        }
        const uint16_t label = st.clusters++;
        // Flood fill (8-connected) for the cluster's bounding box.
        size_t head = 0u;
        size_t tail = 0u;
        s_label[seed] = label;
        s_queue[tail++] = static_cast<uint16_t>(seed);
        box b{cols, -1, rows, -1};
        while (head < tail) {
            const int idx = s_queue[head++];
            const int c = idx % cols;
            const int r = idx / cols;
            if (c < b.c0) b.c0 = c;
            if (c > b.c1) b.c1 = c;
            if (r < b.r0) b.r0 = r;
            if (r > b.r1) b.r1 = r;
            for (int k = 0; k < 8; ++k) {
                const int nc = c + dc[k];
                const int nr = r + dr[k];
                if (nc < 0 || nr < 0 || nc >= cols || nr >= rows) continue;
                const int n = nr * cols + nc;
                if (src.grid[n] != k_occ || s_label[n] != k_no_label) continue;
                s_label[n] = label;
                s_queue[tail++] = static_cast<uint16_t>(n);
            }
        }

        // Only cube-sized groups: a wall, or an L of two walls, would fill the whole area its box spans.
        if (b.c1 - b.c0 + 1 > 2 * need || b.r1 - b.r0 + 1 > 2 * need) continue;
        // Sides are judged on the box as seen, before growing either axis.
        const box seen = b;
        grow_axis(b.c0, b.c1, need, free_beside(src, seen, true, true), free_beside(src, seen, true, false), cols);
        grow_axis(b.r0, b.r1, need, free_beside(src, seen, false, true), free_beside(src, seen, false, false), rows);
        if (b.c0 == seen.c0 && b.c1 == seen.c1 && b.r0 == seen.r0 && b.r1 == seen.r1) continue;

        ++st.grown;
        for (int r = b.r0; r <= b.r1; ++r) {
            for (int c = b.c0; c <= b.c1; ++c) {
                uint8_t& cell = out.grid[r * cols + c];
                if (cell != k_occ) {
                    cell = k_occ;
                    ++st.cells_added;
                }
            }
        }
    }
    return st;
}

}  // namespace perabot::perception
