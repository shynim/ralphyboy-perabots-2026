// Replays a robot run's LiDAR beams and side sonar pings (tools/maze_beams.py) through perception::maze_evidence and
// compares the edges with the rulebook Figure 1 maze (the home maze, 7 Dec). Not an assert test: a debugging tool.
//   replay_maze <beams.txt> [c r side]   the optional edge (side 0 E 1 N 2 W 3 S) prints its votes as they change.
//   NOFRONT=1: leave out the front sonar echoes (F lines).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "maze_evidence.h"

using perabot::perception::edge_vote;
using perabot::perception::maze_evidence;
using perabot::perception::maze_grid;

namespace {
constexpr int k_cols = maze_evidence::k_cols;
constexpr int k_rows = maze_evidence::k_rows;

// Rulebook Figure 1 interior walls: horizontal (col, line k), vertical (line i, row); plus the boundary.
constexpr int k_h[][2] = {{0, 8}, {2, 8}, {1, 7}, {2, 7}, {1, 6}, {0, 5}, {2, 5}, {1, 3}, {2, 3}, {3, 2}, {1, 2}};
constexpr int k_v[][2] = {{1, 7}, {2, 7}, {3, 6}, {1, 5}, {2, 4}, {3, 4}, {1, 3}, {3, 2}, {1, 1}, {2, 1}, {1, 0}, {3, 0}};

bool h_wall(int c, int k) {
    if (k == 0 || k == k_rows) return true;
    for (const auto& w : k_h) {
        if (w[0] == c && w[1] == k) return true;
    }
    return false;
}
bool v_wall(int i, int r) {
    if (i == 0) return r != 8;  // entry door
    if (i == k_cols) return r != 0;  // exit door
    for (const auto& w : k_v) {
        if (w[0] == i && w[1] == r) return true;
    }
    return false;
}
bool truth(int c, int r, int side) {
    switch (side) {
        case 0: return v_wall(c + 1, r);
        case 1: return h_wall(c, r + 1);
        case 2: return v_wall(c, r);
        default: return h_wall(c, r);
    }
}
const char* name(edge_vote v) { return v == edge_vote::wall ? "wall" : v == edge_vote::open ? "open" : "unk"; }
}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::fprintf(stderr, "usage: replay_maze beams.txt [c r side]\n");
        return 2;
    }
    FILE* f = std::fopen(argv[1], "r");
    if (f == nullptr) return 2;
    const bool trace = argc >= 5;
    const int tc = trace ? std::atoi(argv[2]) : 0, tr = trace ? std::atoi(argv[3]) : 0, ts = trace ? std::atoi(argv[4]) : 0;
    static maze_evidence ev;
    char kind[4];
    unsigned long long t = 0ull;
    uint16_t pw = 0xFFFFu, po = 0xFFFFu;
    edge_vote ps = edge_vote::unknown;
    char line[256];
    // FLIPS=1: print every edge that goes from known to unknown (or flips), with the time.
    const bool flips = std::getenv("FLIPS") != nullptr;
    const bool front = std::getenv("NOFRONT") == nullptr;
    edge_vote last[k_rows][k_cols][2]{};
    while (std::fgets(line, sizeof(line), f) != nullptr) {
        if (std::sscanf(line, "%3s", kind) != 1) continue;
        if (kind[0] == 'G') {
            maze_grid g{};
            (void)std::sscanf(line, "G %f %f %f", &g.x0_m, &g.y0_m, &g.pitch_m);
            ev.reset(g);
        } else if (kind[0] == 'B') {
            float ox = 0, oy = 0, hx = 0, hy = 0;
            (void)std::sscanf(line, "B %llu %f %f %f %f", &t, &ox, &oy, &hx, &hy);
            const float r = std::hypot(hx - ox, hy - oy);
            if (r < 0.15f) continue;
            ev.add_beam(ox, oy, std::atan2(hy - oy, hx - ox), r, true);
        } else if (kind[0] == 'S') {
            float sx = 0, sy = 0, a = 0, rng = 0;
            int echo = 0;
            (void)std::sscanf(line, "S %llu %f %f %f %f %d", &t, &sx, &sy, &a, &rng, &echo);
            const float q = a - 1.5707963f * std::round(a / 1.5707963f);
            if (std::fabs(q) > 0.1745f) continue;
            ev.add_side_ping(sx, sy, a, rng, echo != 0);
        } else if (kind[0] == 'F') {
            if (!front) continue;
            float sx = 0, sy = 0, a = 0, rng = 0;
            (void)std::sscanf(line, "F %llu %f %f %f %f", &t, &sx, &sy, &a, &rng);
            const float q = a - 1.5707963f * std::round(a / 1.5707963f);
            if (std::fabs(q) > 0.1745f) continue;
            ev.add_front_ping(sx, sy, a, rng);
        }
        if (flips) {
            for (int r = 0; r < k_rows; ++r) {
                for (int c = 0; c < k_cols; ++c) {
                    for (int sd = 0; sd < 2; ++sd) {
                        const edge_vote v = ev.state(static_cast<uint8_t>(c), static_cast<uint8_t>(r), static_cast<uint8_t>(sd));
                        if (v != last[r][c][sd] && last[r][c][sd] != edge_vote::unknown) {
                            std::printf("flip t %7.2f (%d,%d) %c: %s -> %s\n", static_cast<double>(t) * 1e-6, c, r,
                                        sd == 0 ? 'E' : 'N', name(last[r][c][sd]), name(v));
                        }
                        last[r][c][sd] = v;
                    }
                }
            }
        }
        if (trace) {
            uint16_t w = 0, o = 0;
            ev.votes(static_cast<uint8_t>(tc), static_cast<uint8_t>(tr), static_cast<uint8_t>(ts), w, o);
            const edge_vote s = ev.state(static_cast<uint8_t>(tc), static_cast<uint8_t>(tr), static_cast<uint8_t>(ts));
            if (s != ps || (w / 20u) != (pw / 20u) || (o / 20u) != (po / 20u)) {
                std::printf("t %7.2f s  wall %4u open %4u -> %-4s  %.60s", static_cast<double>(t) * 1e-6, w, o,
                            name(s), line);
                pw = w;
                po = o;
                ps = s;
            }
        }
    }
    std::fclose(f);
    int wrong = 0, unknown = 0, right = 0;
    for (int r = 0; r < k_rows; ++r) {
        for (int c = 0; c < k_cols; ++c) {
            for (int side = 0; side < 4; ++side) {
                if ((side == 2 && c > 0) || (side == 3 && r > 0)) continue;  // each edge once
                const edge_vote s = ev.state(static_cast<uint8_t>(c), static_cast<uint8_t>(r), static_cast<uint8_t>(side));
                if (s == edge_vote::unknown) {
                    ++unknown;
                    continue;
                }
                const bool is_wall = s == edge_vote::wall;
                if (is_wall != truth(c, r, side)) {
                    uint16_t w = 0, o = 0;
                    ev.votes(static_cast<uint8_t>(c), static_cast<uint8_t>(r), static_cast<uint8_t>(side), w, o);
                    std::printf("WRONG (%d,%d) side %d: %s, true %s (wall %u open %u)\n", c, r, side, name(s),
                                truth(c, r, side) ? "wall" : "open", w, o);
                    ++wrong;
                } else {
                    ++right;
                }
            }
        }
    }
    for (int r = 0; r < k_rows; ++r) {
        for (int c = 0; c < k_cols; ++c) {
            float x = 0.0f, y = 0.0f;
            (void)ev.cell_centre(static_cast<uint8_t>(c), static_cast<uint8_t>(r), x, y);
            std::printf("centre %d %d %.4f %.4f\n", c, r, static_cast<double>(x), static_cast<double>(y));
        }
    }
    std::printf("lines x:");
    for (int k = 0; k <= k_cols; ++k) std::printf(" %.0f/%u", static_cast<double>(ev.line_x(static_cast<uint8_t>(k)) * 1000.0f), static_cast<unsigned>(ev.line_hits_x(static_cast<uint8_t>(k))));
    std::printf("\nlines y:");
    for (int k = 0; k <= k_rows; ++k) std::printf(" %.0f/%u", static_cast<double>(ev.line_y(static_cast<uint8_t>(k)) * 1000.0f), static_cast<unsigned>(ev.line_hits_y(static_cast<uint8_t>(k))));
    std::printf("\nedges: right %d unknown %d WRONG %d\n", right, unknown, wrong);
    return 0;
}
