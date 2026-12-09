#include "maze_evidence.h"

#include <cmath>

#include "tuning.h"

namespace perabot::perception {

namespace {
// A return this close to a line is on it (faces are +-6 mm from the centreline).
constexpr float k_hit_tol_m = 0.03f;
// A return up to this far from its grid line is still on that edge: a hand-built maze has segments of one line 5 cm
// apart (home maze, 7 Dec), and the grid is only a fit.
constexpr float k_band_m = 0.06f;
// Once a segment has its own position, its hits and its open band are this close to it.
constexpr float k_seg_tol_m = 0.03f;
constexpr float k_mid_lo = 0.15f;  // the middle of an edge, as a fraction of its length: posts and the
constexpr float k_mid_hi = 0.85f;  // perpendicular walls are at the ends
// A hit further than k_hit_tol_m from its line must be nearer the edge's middle.
constexpr float k_loose_mid_lo = 0.30f;
constexpr float k_loose_mid_hi = 0.70f;
constexpr float k_miss_mid_lo = 0.20f;    // a beam crossing an edge counts as open only well inside it
constexpr float k_miss_mid_hi = 0.80f;
constexpr float k_miss_before_m = 0.03f;  // crossings this close before the beam's own hit are not "through"
// Grid fit: the pitch only from segments spanning this many lines, within this fraction of the configured pitch;
// segments further than k_fit_outlier_m from the first fit are left out of the second.
constexpr int k_pitch_min_span = 3;
constexpr float k_pitch_adapt_max = 0.08f;
constexpr float k_fit_outlier_m = 0.03f;
constexpr float k_fit_max_shift_m = 0.15f;  // the origin never moves further from the lock than this
constexpr uint16_t k_fit_every_hits = 16u;
// Close looks count more: near a line its position error matters least.
constexpr float k_near_m = 0.40f;
constexpr uint16_t k_near_w = 3u;
uint16_t beam_weight(float d_m) noexcept { return (d_m <= k_near_m) ? k_near_w : 1u; }
constexpr uint16_t k_sonar_w = 3u;
constexpr float k_sonar_face_tol_m = 0.04f;
constexpr float k_sonar_beyond_m = 0.06f;  // an echo this far past the face: the edge is open
constexpr float k_sonar_listen_m = 0.55f;  // no echo means nothing within this (sonar_max_range_m 0.60)
constexpr float k_front_beyond_m = 0.06f;  // front echo this far past an edge's face: that edge is open
constexpr float k_front_max_echo_m = 0.58f;  // echoes near the listening limit (0.60) are not trusted (a false
                                              // open vote on a wall in 1 of ~14700, run 20261207_204036)
constexpr float k_half_t = config::geometry::maze_wall_thick_m * 0.5f;
}  // namespace

// ---------------------------------------------------------------- the grid

maze_evidence::grid_fit maze_evidence::fit_grid(bool vertical) const noexcept {
    const float cfg = grid_.pitch_m;
    const float base = vertical ? grid_.x0_m : grid_.y0_m;
    grid_fit out{base, cfg, false};
    const int n_lines = vertical ? k_cols + 1 : k_rows + 1;
    const int n_segs = vertical ? k_rows : k_cols;
    for (int pass = 0; pass < 2; ++pass) {
        const grid_fit prev = out;
        float sw = 0.0f, sk = 0.0f, sp = 0.0f, skk = 0.0f, skp = 0.0f;
        int kmin = 1000, kmax = -1;
        for (int k = 0; k < n_lines; ++k) {
            for (int s = 0; s < n_segs; ++s) {
                const counts& e = vertical ? v_[s][k] : h_[k][s];
                if (e.pos_n < k_edge_min_hits) continue;
                const float p = e.pos_sum / static_cast<float>(e.pos_n);
                if (pass == 1 && std::fabs(p - (prev.origin_m + static_cast<float>(k) * prev.pitch_m)) > k_fit_outlier_m) {
                    continue;
                }
                const float w = static_cast<float>((e.pos_n < 200u) ? e.pos_n : 200u);
                const float fk = static_cast<float>(k);
                sw += w;
                sk += w * fk;
                sp += w * p;
                skk += w * fk * fk;
                skp += w * fk * p;
                kmin = (k < kmin) ? k : kmin;
                kmax = (k > kmax) ? k : kmax;
            }
        }
        if (sw <= 0.0f) return prev;
        float pitch = cfg;
        bool measured = false;
        const float den = sw * skk - sk * sk;
        if (kmax - kmin >= k_pitch_min_span && den > 0.0f) {
            const float p = (sw * skp - sk * sp) / den;
            if (std::fabs(p - cfg) <= k_pitch_adapt_max * cfg) {
                pitch = p;
                measured = true;
            }
        }
        float origin = (sp - pitch * sk) / sw;
        origin = std::fmax(base - k_fit_max_shift_m, std::fmin(base + k_fit_max_shift_m, origin));
        out = grid_fit{origin, pitch, measured};
    }
    return out;
}

void maze_evidence::refit() noexcept {
    fx_ = fit_grid(true);
    fy_ = fit_grid(false);
    hits_since_fit_ = 0u;
}

bool maze_evidence::measured_pitch(float& x_m, float& y_m) const noexcept {
    x_m = fx_.pitch_m;
    y_m = fy_.pitch_m;
    return fx_.pitch_measured || fy_.pitch_measured;
}

uint32_t maze_evidence::line_hits_x(uint8_t k) const noexcept {
    uint32_t n = 0u;
    if (k > k_cols) return 0u;
    for (uint8_t r = 0u; r < k_rows; ++r) n += v_[r][k].pos_n;
    return n;
}

uint32_t maze_evidence::line_hits_y(uint8_t k) const noexcept {
    uint32_t n = 0u;
    if (k > k_rows) return 0u;
    for (uint8_t c = 0u; c < k_cols; ++c) n += h_[k][c].pos_n;
    return n;
}

namespace {
template <typename F>
bool locate_in(F line, int n, float v, int& idx, float& f) noexcept {
    float lo = line(0);
    if (v < lo) return false;
    for (int k = 1; k < n; ++k) {
        const float hi = line(k);
        if (v <= hi) {
            idx = k - 1;
            f = (v - lo) / (hi - lo);
            return true;
        }
        lo = hi;
    }
    return false;
}
}  // namespace

bool maze_evidence::locate_x(float v, int& idx, float& f) const noexcept {
    return locate_in([this](int k) { return line_x(static_cast<uint8_t>(k)); }, k_cols + 1, v, idx, f);
}
bool maze_evidence::locate_y(float v, int& idx, float& f) const noexcept {
    return locate_in([this](int k) { return line_y(static_cast<uint8_t>(k)); }, k_rows + 1, v, idx, f);
}

void maze_evidence::reset(const maze_grid& g) noexcept {
    grid_ = g;
    for (auto& row : v_) {
        for (counts& e : row) e = counts{};
    }
    for (auto& row : h_) {
        for (counts& e : row) e = counts{};
    }
    refit();
}

namespace {
// Both sides walls = midway between them; one = half a cell from it; none = the grid.
float between(float lo_line, float hi_line, bool lo_wall, bool hi_wall, float lo_pos, float hi_pos) noexcept {
    const float half = 0.5f * (hi_line - lo_line);
    if (lo_wall && hi_wall) return 0.5f * (lo_pos + hi_pos);
    if (lo_wall) return lo_pos + half;
    if (hi_wall) return hi_pos - half;
    return lo_line + half;
}
}  // namespace

bool maze_evidence::cell_centre(uint8_t c, uint8_t r, float& x, float& y) const noexcept {
    if (c >= k_cols || r >= k_rows) return false;
    const auto wall = [this, c, r](uint8_t side) { return state(c, r, side) == edge_vote::wall; };
    x = between(line_x(c), line_x(static_cast<uint8_t>(c + 1u)), wall(2u), wall(0u), edge_pos(c, r, 2u),
                edge_pos(c, r, 0u));
    y = between(line_y(r), line_y(static_cast<uint8_t>(r + 1u)), wall(3u), wall(1u), edge_pos(c, r, 3u),
                edge_pos(c, r, 1u));
    return true;
}

float maze_evidence::edge_pos(uint8_t c, uint8_t r, uint8_t side, bool* measured) const noexcept {
    const counts* e = edge_ptr(c, r, side);
    if (e == nullptr) return NAN;
    float line = 0.0f;
    switch (side & 3u) {
        case 0u: line = line_x(static_cast<uint8_t>(c + 1u)); break;
        case 1u: line = line_y(static_cast<uint8_t>(r + 1u)); break;
        case 2u: line = line_x(c); break;
        default: line = line_y(r); break;
    }
    if (measured != nullptr) *measured = e->pos_n >= k_edge_min_hits;
    return seg_pos(*e, line);
}

// ---------------------------------------------------------------- votes

void maze_evidence::vote(counts& e, bool wall, uint16_t w, bool near) noexcept {
    uint16_t& n = wall ? e.wall : e.open;
    n = static_cast<uint16_t>((n > 60000u) ? n : n + w);
    if (near && wall) e.near_wall = true;
    if (near) {
        uint16_t& other = wall ? e.open : e.wall;
        other = static_cast<uint16_t>(other - (other + 7u) / 8u);
    }
}

void maze_evidence::take_hit(float lx, float ly, float hx, float hy, float r_m) noexcept {
    int row = 0, col = 0;
    float fy = 0.0f, fx = 0.0f;
    const bool in_y = locate_y(hy, row, fy);
    const bool in_x = locate_x(hx, col, fx);
    if (!in_x && !in_y) return;
    // The nearest grid line in each direction (the hit lies in cell interval col / row, or just outside the maze).
    const int kx = in_x ? ((fx < 0.5f) ? col : col + 1) : ((hx < line_x(0u)) ? 0 : static_cast<int>(k_cols));
    const int ky = in_y ? ((fy < 0.5f) ? row : row + 1) : ((hy < line_y(0u)) ? 0 : static_cast<int>(k_rows));
    const float dx = std::fabs(hx - line_x(static_cast<uint8_t>(kx)));
    const float dy = std::fabs(hy - line_y(static_cast<uint8_t>(ky)));

    counts* e = nullptr;
    float centre = 0.0f;
    float line = 0.0f;
    // On a vertical line's edge (row `row`)? Within the band, on the middle (narrower when off the line).
    if (in_y && dx <= k_band_m &&
        ((dx <= k_hit_tol_m) ? (fy >= k_mid_lo && fy <= k_mid_hi) : (fy >= k_loose_mid_lo && fy <= k_loose_mid_hi))) {
        e = &v_[row][kx];
        centre = hx + ((lx < hx) ? k_half_t : -k_half_t);  // the face seen -> the centreline
        line = line_x(static_cast<uint8_t>(kx));
    } else if (in_x && dy <= k_band_m &&
               ((dy <= k_hit_tol_m) ? (fx >= k_mid_lo && fx <= k_mid_hi)
                                    : (fx >= k_loose_mid_lo && fx <= k_loose_mid_hi))) {
        e = &h_[ky][col];
        centre = hy + ((ly < hy) ? k_half_t : -k_half_t);
        line = line_y(static_cast<uint8_t>(ky));
    }
    if (e == nullptr) return;
    if (e->pos_n >= k_edge_min_hits && std::fabs(centre - seg_pos(*e, line)) > k_seg_tol_m) return;  // not this wall
    // The end of a perpendicular wall that meets this edge's line (hand-built mazes: up to 5 cm off its own line, and
    // reaching past it): a hit on that wall's face is not this edge (robot 7 Dec: an open doorway made unknown by a
    // wall end seen from 15 cm, then taken as a wall after a look).
    if (e == &v_[row][kx]) {
        for (int k = row; k <= row + 1; ++k) {
            for (int c = kx - 1; c <= kx; ++c) {
                if (c < 0 || c >= static_cast<int>(k_cols) || k > static_cast<int>(k_rows)) continue;
                if (on_wall_face(h_[k][c], line_y(static_cast<uint8_t>(k)), hy)) return;
            }
        }
    } else {
        for (int k = col; k <= col + 1; ++k) {
            for (int r = ky - 1; r <= ky; ++r) {
                if (r < 0 || r >= static_cast<int>(k_rows) || k > static_cast<int>(k_cols)) continue;
                if (on_wall_face(v_[r][k], line_x(static_cast<uint8_t>(k)), hx)) return;
            }
        }
    }
    vote(*e, true, beam_weight(r_m), r_m <= k_near_m);
    if (e->pos_n < k_edge_max_hits) {
        e->pos_sum += centre;
        ++e->pos_n;
        if (e->pos_n == k_edge_min_hits || ++hits_since_fit_ >= k_fit_every_hits) refit();
    }
}

void maze_evidence::take_misses(float lx, float ly, float ca, float sa, float reach, bool vertical) noexcept {
    const float d = vertical ? ca : sa;  // the beam's speed across these lines
    if (std::fabs(d) <= 1e-4f) return;
    const float o = vertical ? lx : ly;
    const int n_lines = vertical ? k_cols + 1 : k_rows + 1;
    for (int k = 0; k < n_lines; ++k) {
        const float line = vertical ? line_x(static_cast<uint8_t>(k)) : line_y(static_cast<uint8_t>(k));
        const float t = (line - o) / d;
        if (t <= 0.0f || t > reach + k_band_m / std::fabs(d)) continue;
        int seg = 0;
        float f = 0.0f;
        const bool in = vertical ? locate_y(ly + t * sa, seg, f) : locate_x(lx + t * ca, seg, f);
        if (!in || f < k_miss_mid_lo || f > k_miss_mid_hi) continue;
        counts& e = vertical ? v_[seg][k] : h_[k][seg];
        const bool own = e.pos_n >= k_edge_min_hits;
        const float pos = seg_pos(e, line);
        const float band = own ? k_seg_tol_m : k_band_m;
        const float t_near = (pos - ((d > 0.0f) ? band : -band) - o) / d;
        const float t_far = (pos + ((d > 0.0f) ? band : -band) - o) / d;
        if (t_near <= 0.0f || t_far > reach) continue;  // started inside the band, or stopped in it
        int seg2 = 0;
        float f2 = 0.0f;  // still on this edge's middle at the far side of the band
        const bool in2 = vertical ? locate_y(ly + t_far * sa, seg2, f2) : locate_x(lx + t_far * ca, seg2, f2);
        if (!in2 || seg2 != seg || f2 < k_miss_mid_lo || f2 > k_miss_mid_hi) continue;
        vote(e, false, beam_weight(t), t <= k_near_m);
    }
}

void maze_evidence::add_beam(float lx, float ly, float a_rad, float r_m, bool valid) noexcept {
    if (!(grid_.pitch_m > 0.0f) || !valid) return;  // a beam without a return says nothing
    const float ca = std::cos(a_rad);
    const float sa = std::sin(a_rad);
    if (r_m <= config::tuning::maze_lidar_max_m) take_hit(lx, ly, lx + r_m * ca, ly + r_m * sa, r_m);
    // Edges the beam passed through before its hit, only near the robot.
    const float reach = std::fmin(r_m - k_miss_before_m, config::tuning::maze_lidar_open_max_m);
    if (reach <= 0.0f) return;
    take_misses(lx, ly, ca, sa, reach, true);
    take_misses(lx, ly, ca, sa, reach, false);
}

void maze_evidence::add_side_ping(float sx, float sy, float axis_rad, float range_m, bool echo) noexcept {
    if (!(grid_.pitch_m > 0.0f)) return;
    const float ca = std::cos(axis_rad);
    const float sa = std::sin(axis_rad);
    const bool along_x = std::fabs(ca) >= std::fabs(sa);  // looking at a vertical line
    const float dir = along_x ? ca : sa;
    const float s_axis = along_x ? sx : sy;
    // The first grid line ahead of the sensor along the axis.
    const int n = along_x ? k_cols + 1 : k_rows + 1;
    int k = -1;
    float best = 1e9f;
    for (int j = 0; j < n; ++j) {
        const float line = along_x ? line_x(static_cast<uint8_t>(j)) : line_y(static_cast<uint8_t>(j));
        const float dd = (line - s_axis) * ((dir > 0.0f) ? 1.0f : -1.0f);
        if (dd > 0.0f && dd < best) {
            best = dd;
            k = j;
        }
    }
    if (k < 0) return;
    // Where the axis meets that line, along it: the middle of one edge only.
    const float dist_line = best / std::fmax(std::fabs(dir), 0.5f);
    int seg = 0;
    float f = 0.0f;
    const bool in = along_x ? locate_y(sy + dist_line * sa, seg, f) : locate_x(sx + dist_line * ca, seg, f);
    if (!in || f < k_mid_lo || f > k_mid_hi) return;
    counts& e = along_x ? v_[seg][k] : h_[k][seg];
    // The face of that segment: its own position if measured.
    const float line = along_x ? line_x(static_cast<uint8_t>(k)) : line_y(static_cast<uint8_t>(k));
    const float face = std::fabs(seg_pos(e, line) - s_axis) - k_half_t;
    bool wall = false;
    if (echo && std::fabs(range_m - face) <= k_sonar_face_tol_m) {
        wall = true;
    } else if ((echo && range_m > face + k_sonar_beyond_m) || (!echo && face < k_sonar_listen_m)) {
        wall = false;
    } else {
        return;  // something nearer than the line (not centred?), or the line out of hearing: no vote
    }
    vote(e, wall, k_sonar_w, true);
}

void maze_evidence::add_front_ping(float sx, float sy, float axis_rad, float range_m) noexcept {
    if (!(grid_.pitch_m > 0.0f) || range_m > k_front_max_echo_m) return;
    const float ca = std::cos(axis_rad);
    const float sa = std::sin(axis_rad);
    const bool along_x = std::fabs(ca) >= std::fabs(sa);  // looking at vertical lines
    const float dir = along_x ? ca : sa;
    const float sgn = (dir > 0.0f) ? 1.0f : -1.0f;
    const float s_axis = along_x ? sx : sy;
    const float reach = range_m - k_front_beyond_m;  // <= 0.52 m: about 2 cells
    const int n = along_x ? k_cols + 1 : k_rows + 1;
    for (int step = 0; step < n; ++step) {  // the lines in the direction of travel, nearest first
        const int k = (sgn > 0.0f) ? step : n - 1 - step;
        const float line = along_x ? line_x(static_cast<uint8_t>(k)) : line_y(static_cast<uint8_t>(k));
        const float dd = (line - s_axis) * sgn;
        if (dd <= 0.0f) continue;
        const float dist_line = dd / std::fmax(std::fabs(dir), 0.5f);
        int seg = 0;
        float f = 0.0f;
        const bool in = along_x ? locate_y(sy + dist_line * sa, seg, f) : locate_x(sx + dist_line * ca, seg, f);
        if (!in || f < k_mid_lo || f > k_mid_hi) return;  // off the row's middle: cannot tell which edge
        counts& e = along_x ? v_[seg][k] : h_[k][seg];
        const float face = std::fabs(seg_pos(e, line) - s_axis) - k_half_t;
        if (face > reach) return;
        vote(e, false, k_sonar_w, true);
    }
}

// ---------------------------------------------------------------- states

maze_evidence::counts* maze_evidence::edge_ptr(uint8_t c, uint8_t r, uint8_t side) noexcept {
    return const_cast<counts*>(static_cast<const maze_evidence*>(this)->edge_ptr(c, r, side));
}

const maze_evidence::counts* maze_evidence::edge_ptr(uint8_t c, uint8_t r, uint8_t side) const noexcept {
    if (c >= k_cols || r >= k_rows) return nullptr;
    switch (side & 3u) {
        case 0u: return &v_[r][c + 1u];
        case 1u: return &h_[r + 1u][c];
        case 2u: return &v_[r][c];
        default: return &h_[r][c];
    }
}

void maze_evidence::votes(uint8_t c, uint8_t r, uint8_t side, uint16_t& wall, uint16_t& open) const noexcept {
    const counts* e = edge_ptr(c, r, side);
    wall = (e != nullptr) ? e->wall : 0u;
    open = (e != nullptr) ? e->open : 0u;
}

edge_vote maze_evidence::state(uint8_t c, uint8_t r, uint8_t side) const noexcept {
    const counts* e = edge_ptr(c, r, side);
    if (e == nullptr) return edge_vote::unknown;
    // A real wall stops beams (few open votes), a real opening gets no returns on it: anything mixed stays unknown,
    // so the robot goes closer to look.
    if (e->wall >= k_wall_votes && e->near_wall && e->open * 4u <= e->wall) return edge_vote::wall;
    if (e->open >= k_open_votes && e->wall * 8u <= e->open) return edge_vote::open;
    return edge_vote::unknown;
}

bool maze_evidence::cell_of(float x, float y, uint8_t& c, uint8_t& r) const noexcept {
    int ci = 0, ri = 0;
    float f = 0.0f;
    if (!locate_x(x, ci, f) || !locate_y(y, ri, f)) return false;
    c = static_cast<uint8_t>(ci);
    r = static_cast<uint8_t>(ri);
    return true;
}

}  // namespace perabot::perception
