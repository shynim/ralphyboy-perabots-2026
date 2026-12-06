#include "cube_complete.h"

#include <cmath>
#include <cstdlib>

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

// Free cells inside a box (the cells the LiDAR has seen through, and the robot's own surroundings: a cube cannot
// stand there).
int free_inside(const core::map_snapshot& m, const box& b, const cube_complete_view* view) {
    int n = 0;
    for (int r = b.r0; r <= b.r1; ++r) {
        for (int c = b.c0; c <= b.c1; ++c) {
            bool fr = m.grid[r * m.cols + c] == k_free;
            if (!fr && view != nullptr) {
                const float x = m.origin_x_m + (static_cast<float>(c) + 0.5f) * m.cell_size_m;
                const float y = m.origin_y_m + (static_cast<float>(r) + 0.5f) * m.cell_size_m;
                fr = std::hypot(x - view->robot_x_m, y - view->robot_y_m) <= view->radius_m;
            }
            n += fr ? 1 : 0;
        }
    }
    return n;
}

// Places a need x need window (clipped to the map) that contains the seen box and covers the fewest free cells, so
// the cube grows into the unseen side. Ties: the window centred nearest the seen box's centre (the first such).
box place_cube(const core::map_snapshot& m, const box& seen, int need, const cube_complete_view* view, int& out_free) {
    const int cols = static_cast<int>(m.cols);
    const int rows = static_cast<int>(m.rows);
    const int w = seen.c1 - seen.c0 + 1;
    const int h = seen.r1 - seen.r0 + 1;
    const int span_c = (w < need) ? need : w;
    const int span_r = (h < need) ? need : h;
    box best = seen;
    int best_free = 1 << 30;
    int best_off = 1 << 30;
    for (int c0 = seen.c1 - span_c + 1; c0 <= seen.c0; ++c0) {
        for (int r0 = seen.r1 - span_r + 1; r0 <= seen.r0; ++r0) {
            box b{c0, c0 + span_c - 1, r0, r0 + span_r - 1};
            if (b.c0 < 0) b.c0 = 0;
            if (b.r0 < 0) b.r0 = 0;
            if (b.c1 > cols - 1) b.c1 = cols - 1;
            if (b.r1 > rows - 1) b.r1 = rows - 1;
            const int fr = free_inside(m, b, view);
            // Offset of the window's centre from the seen box's centre, in half cells.
            const int off = std::abs((b.c0 + b.c1) - (seen.c0 + seen.c1)) + std::abs((b.r0 + b.r1) - (seen.r0 + seen.r1));
            if (fr < best_free || (fr == best_free && off < best_off)) {
                best = b;
                best_free = fr;
                best_off = off;
            }
        }
    }
    out_free = best_free;
    return best;
}

// Does the cluster `label` (cells s_queue[0..n), bounding box b) show a straight face?
bool has_face(const core::map_snapshot& m, uint16_t label, size_t n, const box& b, const cube_complete_opts& o) {
    const int cols = static_cast<int>(m.cols);
    // A row or column run of touching cells.
    for (int r = b.r0; r <= b.r1; ++r) {
        int run = 0;
        for (int c = b.c0; c <= b.c1; ++c) {
            run = (s_label[r * cols + c] == label) ? run + 1 : 0;
            if (run >= o.face_cells) return true;
        }
    }
    for (int c = b.c0; c <= b.c1; ++c) {
        int run = 0;
        for (int r = b.r0; r <= b.r1; ++r) {
            run = (s_label[r * cols + c] == label) ? run + 1 : 0;
            if (run >= o.face_cells) return true;
        }
    }
    // A straight thin diagonal (principal axis of the cell centres).
    if (n < 3u) return false;
    float mx = 0.0f;
    float my = 0.0f;
    for (size_t i = 0u; i < n; ++i) {
        mx += static_cast<float>(s_queue[i] % cols);
        my += static_cast<float>(s_queue[i] / cols);
    }
    mx /= static_cast<float>(n);
    my /= static_cast<float>(n);
    float sxx = 0.0f;
    float syy = 0.0f;
    float sxy = 0.0f;
    for (size_t i = 0u; i < n; ++i) {
        const float dx = static_cast<float>(s_queue[i] % cols) - mx;
        const float dy = static_cast<float>(s_queue[i] / cols) - my;
        sxx += dx * dx;
        syy += dy * dy;
        sxy += dx * dy;
    }
    const float th = 0.5f * std::atan2(2.0f * sxy, sxx - syy);
    const float ux = std::cos(th);
    const float uy = std::sin(th);
    float lo = 1e9f;
    float hi = -1e9f;
    float off2 = 0.0f;
    for (size_t i = 0u; i < n; ++i) {
        const float dx = static_cast<float>(s_queue[i] % cols) - mx;
        const float dy = static_cast<float>(s_queue[i] / cols) - my;
        const float a = dx * ux + dy * uy;
        const float d = -dx * uy + dy * ux;
        lo = std::fmin(lo, a);
        hi = std::fmax(hi, a);
        off2 += d * d;
    }
    const float rms_cells = std::sqrt(off2 / static_cast<float>(n));
    return (hi - lo) * m.cell_size_m >= o.face_min_m && rms_cells <= 0.45f;
}

}  // namespace

cube_complete_stats complete_cubes(const core::map_snapshot& src, core::map_snapshot& out, float cube_size_m,
                                   const cube_complete_view* view, const cube_complete_opts* opts) noexcept {
    cube_complete_stats st{0u, 0u, 0u, 0u, 0u, 0u, false};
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
        if (opts != nullptr && opts->require_face && !has_face(src, label, tail, b, *opts)) {
            ++st.no_face;
            continue;
        }
        const box seen = b;
        int covered_free = 0;
        b = place_cube(src, seen, need, view, covered_free);
        // A seen corner cell's box must cover the two edge strips through it (rays graze a corner, so the cells
        // beside it read free): 2 (need - 1) cells. More = open floor round it: a false return or a wrong pose, not
        // a cube to grow.
        if (covered_free > 2 * (need - 1)) {
            ++st.refused;
            continue;
        }
        if (opts != nullptr && opts->boxes != nullptr && st.boxes < opts->max_boxes) {
            opts->boxes[st.boxes++] = cube_box{static_cast<int16_t>(b.c0), static_cast<int16_t>(b.c1),
                                               static_cast<int16_t>(b.r0), static_cast<int16_t>(b.r1)};
        }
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
