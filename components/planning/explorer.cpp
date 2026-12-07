#include "explorer.h"

#ifdef EXPLORER_DEBUG
#include <cstdio>
#endif

namespace perabot::planning {

namespace {
constexpr uint8_t k_entry_c = config::geometry::maze_entry_col;
constexpr uint8_t k_entry_r = config::geometry::maze_entry_row;
constexpr uint8_t k_exit_c = config::geometry::maze_exit_col;
constexpr uint8_t k_exit_r = config::geometry::maze_exit_row;
constexpr uint8_t k_inf8 = maze_model::k_unreachable;
constexpr uint8_t k_cells = maze_model::k_cells;
constexpr uint16_t k_states = static_cast<uint16_t>(k_cells) * 4u;  // cell * 4 + heading
constexpr uint16_t k_inf = 0xFFFFu;
constexpr uint8_t k_no_parent = 0xFFu;

uint16_t sat_add(uint16_t a, uint16_t b) noexcept {
    const uint32_t s = static_cast<uint32_t>(a) + b;
    return (a == k_inf || b == k_inf || s >= k_inf) ? k_inf : static_cast<uint16_t>(s);
}

bool is_door_cell(uint8_t c, uint8_t r) noexcept {
    return (c == k_entry_c && r == k_entry_r) || (c == k_exit_c && r == k_exit_r);
}

uint8_t state_of(uint8_t cell, heading4 h) noexcept { return static_cast<uint8_t>(cell * 4u + static_cast<uint8_t>(h)); }

// Dijkstra over (cell, heading) from the given start states (cost 0): a 90 deg turn costs k_turn_units, a cell
// forward through a known-open edge k_cell_units, through an unknown edge too if `optimistic` (k_cell_units +
// k_unknown_units). parent (optional) = the state each came from. Binary heap (lazy: stale entries skipped).
void dijkstra(const maze_model& m, const uint8_t* starts, uint8_t n_starts, bool optimistic, uint16_t dist[k_states],
              uint8_t* parent) noexcept {
    constexpr uint16_t k_heap_max = k_states * 3u + 8u;
    static uint32_t heap[k_heap_max];  // (dist << 8) | state; static: off the stack (one caller task: PLAN)
    uint16_t hn = 0u;
    auto push = [&](uint16_t d, uint8_t st) {
        if (hn >= k_heap_max) return;
        uint16_t i = hn++;
        heap[i] = (static_cast<uint32_t>(d) << 8) | st;
        while (i > 0u && heap[(i - 1u) / 2u] > heap[i]) {
            const uint32_t t = heap[i];
            heap[i] = heap[(i - 1u) / 2u];
            heap[(i - 1u) / 2u] = t;
            i = static_cast<uint16_t>((i - 1u) / 2u);
        }
    };
    auto pop = [&]() {
        const uint32_t top = heap[0];
        heap[0] = heap[--hn];
        uint16_t i = 0u;
        for (;;) {
            const uint16_t l = static_cast<uint16_t>(2u * i + 1u), r = static_cast<uint16_t>(l + 1u);
            uint16_t m2 = i;
            if (l < hn && heap[l] < heap[m2]) m2 = l;
            if (r < hn && heap[r] < heap[m2]) m2 = r;
            if (m2 == i) break;
            const uint32_t t = heap[i];
            heap[i] = heap[m2];
            heap[m2] = t;
            i = m2;
        }
        return top;
    };
    for (uint16_t st = 0u; st < k_states; ++st) {
        dist[st] = k_inf;
        if (parent != nullptr) parent[st] = k_no_parent;
    }
    for (uint8_t i = 0u; i < n_starts; ++i) {
        dist[starts[i]] = 0u;
        push(0u, starts[i]);
    }
    while (hn > 0u) {
        const uint32_t top = pop();
        const uint16_t du = static_cast<uint16_t>(top >> 8);
        const uint8_t u = static_cast<uint8_t>(top & 0xFFu);
        if (du != dist[u]) continue;
        const uint8_t cell = static_cast<uint8_t>(u / 4u);
        const heading4 h = static_cast<heading4>(u % 4u);
        const uint8_t c = cell % maze_model::k_cols;
        const uint8_t r = cell / maze_model::k_cols;
        uint8_t next[3];
        uint16_t cost[3];
        uint8_t n = 0u;
        next[n] = state_of(cell, turn_left(h));
        cost[n++] = k_turn_units;
        next[n] = state_of(cell, turn_right(h));
        cost[n++] = k_turn_units;
        uint8_t nc = 0u, nr = 0u;
        const edge_state e = m.edge(c, r, h);
        if ((e == edge_state::open || (optimistic && e == edge_state::unknown)) &&
            maze_model::neighbour(c, r, h, nc, nr)) {
            next[n] = state_of(maze_model::index(nc, nr), h);
            cost[n++] = (e == edge_state::open) ? k_cell_units : static_cast<uint16_t>(k_cell_units + k_unknown_units);
        }
        for (uint8_t k = 0u; k < n; ++k) {
            const uint8_t v = next[k];
            const uint16_t nd = static_cast<uint16_t>(du + cost[k]);
            if (nd < dist[v]) {
                dist[v] = nd;
                if (parent != nullptr) parent[v] = u;
                push(nd, v);
            }
        }
    }
}

// The first cell step on the parent chain from the start to `goal` (false: no forward move on it).
bool first_move(const uint8_t* parent, uint8_t goal, heading4& dir) noexcept {
    uint8_t s = goal;
    bool found = false;
    for (uint16_t guard = 0u; guard < k_states && parent[s] != k_no_parent; ++guard) {
        const uint8_t p = parent[s];
        if (p / 4u != s / 4u) {  // a cell step from p to s: its heading is the move's direction
            dir = static_cast<heading4>(s % 4u);
            found = true;
        }
        s = p;
    }
    return found;
}

// A stop of the tour. Read: one state (the dead end's neighbour, facing in). Look: any heading in 1-2 cells.
struct stop {
    bool read;
    bool far;  // not reachable yet: never the first stop
    uint8_t n_states;
    uint8_t states[8];
    uint8_t tc;  // read: the dead end; look: the cell (first one)
    uint8_t tr;
};

bool here_cell_is(uint8_t c, uint8_t r, uint8_t cell) noexcept { return maze_model::index(c, r) == cell; }

// Identifies a stop from one call to the next: read = its dead end; look / far = its cells.
uint16_t stop_key(const stop& s) noexcept {
    if (s.read) return static_cast<uint16_t>(0x8000u | (s.tr * maze_model::k_cols + s.tc));
    const uint16_t a = s.states[0] / 4u;
    const uint16_t b = (s.n_states > 4u) ? static_cast<uint16_t>(s.states[4] / 4u) : 0x3Fu;
    return static_cast<uint16_t>((s.far ? 0x4000u : 0u) | (b << 6) | a);
}

uint16_t arrive(const uint16_t* dist, const stop& s, uint8_t* at = nullptr) noexcept {
    uint16_t best = k_inf;
    for (uint8_t i = 0u; i < s.n_states; ++i) {
        if (dist[s.states[i]] < best) {
            best = dist[s.states[i]];
            if (at != nullptr) *at = s.states[i];
        }
    }
    return best;
}

bool on_shortest(const uint8_t* da, const uint8_t* db, uint8_t i, uint8_t j, uint8_t len) noexcept {
    return (da[i] != k_inf8 && db[j] != k_inf8 && da[i] + 1u + db[j] == len) ||
           (da[j] != k_inf8 && db[i] != k_inf8 && da[j] + 1u + db[i] == len);
}

// Tour cost through `order` (stops), from the start row/col [n] to the exit column [n].
uint32_t tour_cost(const explore_work& w, const uint8_t* order, uint8_t n) noexcept {
    uint32_t sum = 0u;
    uint8_t prev = n;
    for (uint8_t i = 0u; i < n; ++i) {
        sum += w.d[prev][order[i]];
        prev = order[i];
    }
    return sum + w.d[prev][n];
}
// Heuristic tour with stop f0 first: nearest next, then improve (move one stop elsewhere, reverse a stretch) while it
// gets cheaper; f0 stays first. Returns the cost.
uint32_t tour_from(const explore_work& w, uint8_t n, uint8_t f0, uint8_t* order) noexcept {
    bool used[k_tour_max_stops]{};
    order[0] = f0;
    used[f0] = true;
    for (uint8_t k = 1u; k < n; ++k) {
        uint8_t pick = 0xFFu;
        for (uint8_t j = 0u; j < n; ++j) {
            if (!used[j] && (pick == 0xFFu || w.d[order[k - 1u]][j] < w.d[order[k - 1u]][pick])) pick = j;
        }
        used[pick] = true;
        order[k] = pick;
    }
    uint32_t best = tour_cost(w, order, n);
    uint8_t trial[k_tour_max_stops];
    bool better = true;
    for (uint8_t pass = 0u; pass < 12u && better; ++pass) {
        better = false;
        for (uint8_t i = 1u; i < n; ++i) {  // relocate order[i] to position k (>= 1)
            for (uint8_t k = 1u; k < n; ++k) {
                if (k == i) continue;
                uint8_t t = 0u;
                for (uint8_t q = 0u; q < n; ++q) {
                    if (q == i) continue;
                    if (t == k) trial[t++] = order[i];
                    trial[t++] = order[q];
                }
                if (t == k) trial[t++] = order[i];
                const uint32_t v = tour_cost(w, trial, n);
                if (v < best) {
                    best = v;
                    for (uint8_t q = 0u; q < n; ++q) order[q] = trial[q];
                    better = true;
                }
            }
        }
        for (uint8_t i = 1u; i + 1u < n; ++i) {  // reverse order[i..k]
            for (uint8_t k = static_cast<uint8_t>(i + 1u); k < n; ++k) {
                for (uint8_t q = 0u; q < n; ++q) trial[q] = order[q];
                for (uint8_t a = i, b = k; a < b; ++a, --b) {
                    const uint8_t tmp = trial[a];
                    trial[a] = trial[b];
                    trial[b] = tmp;
                }
                const uint32_t v = tour_cost(w, trial, n);
                if (v < best) {
                    best = v;
                    for (uint8_t q = 0u; q < n; ++q) order[q] = trial[q];
                    better = true;
                }
            }
        }
    }
    return best;
}
}  // namespace

bool maybe_dead_end(const maze_model& m, uint8_t c, uint8_t r) noexcept {
    if (is_door_cell(c, r)) return false;
    const uint8_t open = m.count(c, r, edge_state::open);
    const uint8_t wall = m.count(c, r, edge_state::wall);
    if (open >= 2u || wall == 4u) return false;  // a corridor / junction, or closed in
    return !(wall == 3u && open == 1u);           // decided dead end
}

bool route_step(const maze_model& m, uint8_t c, uint8_t r, heading4 h, uint8_t tc, uint8_t tr, heading4& dir) noexcept {
    if (c == tc && r == tr) return false;
    uint16_t dist[k_states];
    uint8_t parent[k_states];
    const uint8_t s0 = state_of(maze_model::index(c, r), h);
    dijkstra(m, &s0, 1u, false, dist, parent);
    stop goal{};
    for (uint8_t k = 0u; k < 4u; ++k) goal.states[goal.n_states++] = state_of(maze_model::index(tc, tr), static_cast<heading4>(k));
    uint8_t at = 0u;
    if (arrive(dist, goal, &at) == k_inf) return false;
    return first_move(parent, at, dir);
}

explore_step explore_next(const maze_model& m, uint8_t c, uint8_t r, heading4 h, explore_work& w) noexcept {
    explore_step out{};
    out.action = explore_action::done;
    out.dir = h;
    out.target_c = c;
    out.target_r = r;
    out.complete = true;
    out.exact = true;

    // Optimistic (unknown = open) cell distances: what could matter at all.
    uint8_t d_rob[k_cells], de[k_cells], dx[k_cells];
    m.distances(c, r, true, d_rob);
    m.distances(k_entry_c, k_entry_r, true, de);
    m.distances(k_exit_c, k_exit_r, true, dx);
    uint8_t dp_known[k_cells];
    m.distances(k_entry_c, k_entry_r, false, dp_known);
    const uint8_t exit_i = maze_model::index(k_exit_c, k_exit_r);
    const uint8_t l_opt = de[exit_i];
    const bool path_question = l_opt != k_inf8 && l_opt < dp_known[exit_i];

    // Known-open reach from the robot (cells x headings), with the way back for the first step.
    uint16_t d0[k_states];
    uint8_t parent[k_states];
    const uint8_t s0 = state_of(maze_model::index(c, r), h);
    dijkstra(m, &s0, 1u, false, d0, parent);
    auto reachable = [&](uint8_t cell) {
        for (uint8_t k = 0u; k < 4u; ++k) {
            if (d0[cell * 4u + k] != k_inf) return true;
        }
        return false;
    };

    // Needed cells not reachable through known-open edges: the unknown edges on the optimistic way there matter too.
    bool needed_far[k_cells]{};
    bool any_far = false;
    for (uint8_t i = 0u; i < k_cells; ++i) {
        const uint8_t cc = i % maze_model::k_cols, rr = i / maze_model::k_cols;
        bool needed = i == exit_i;
        if (m.dead_end(cc, rr) && !is_door_cell(cc, rr) && !m.visited(cc, rr)) needed = true;
        if (maybe_dead_end(m, cc, rr)) needed = true;
        if (needed && !reachable(i) && d_rob[i] != k_inf8) {
            needed_far[i] = true;
            any_far = true;
            m.distances(cc, rr, true, w.far_d[i]);
        }
    }

    stop stops[k_tour_max_stops];
    uint8_t n = 0u;
    bool here_look = false;
    uint8_t here_side = 0u;
    uint16_t here_turn = k_inf;
    // A look's cells: visiting any one answers it. A look whose cells include all of another look's is not needed.
    auto subset = [](const stop& a, const stop& b) {  // every cell of a is a cell of b
        for (uint8_t x = 0u; x < a.n_states; x += 4u) {
            bool in = false;
            for (uint8_t y = 0u; y < b.n_states; y += 4u) in = in || (a.states[x] / 4u == b.states[y] / 4u);
            if (!in) return false;
        }
        return true;
    };
    auto add_stop = [&](const stop& s) {
        if (!s.read) {
            for (uint8_t i = 0u; i < n; ++i) {
                if (stops[i].read || stops[i].far || s.far) continue;
                if (subset(stops[i], s)) return;  // already answered on the way to that one
                if (subset(s, stops[i])) {        // this one is narrower: it replaces that one
                    stops[i] = s;
                    return;
                }
            }
        }
        if (n < k_tour_max_stops) {
            stops[n++] = s;
        } else {
            out.complete = false;
        }
    };

    // Reads: known dead ends not visited, from their neighbour facing in.
    for (uint8_t i = 0u; i < k_cells; ++i) {
        const uint8_t cc = i % maze_model::k_cols, rr = i / maze_model::k_cols;
        if (!m.dead_end(cc, rr) || is_door_cell(cc, rr) || m.visited(cc, rr)) continue;
        for (uint8_t sd = 0u; sd < 4u; ++sd) {
            const heading4 side = static_cast<heading4>(sd);
            uint8_t nc = 0u, nr = 0u;
            if (m.edge(cc, rr, side) != edge_state::open || !maze_model::neighbour(cc, rr, side, nc, nr)) continue;
            const uint8_t ni = maze_model::index(nc, nr);
            if (!reachable(ni)) continue;  // its way in is still unknown: needed_far finds the edges to look at
            stop s{};
            s.read = true;
            s.states[s.n_states++] = state_of(ni, reverse(side));
            s.tc = cc;
            s.tr = rr;
            add_stop(s);
            ++out.reads;
        }
    }

    // Looks: unknown edges that matter, from a reachable cell on either side.
    for (uint8_t i = 0u; i < k_cells; ++i) {
        const uint8_t cc = i % maze_model::k_cols, rr = i / maze_model::k_cols;
        if (d_rob[i] == k_inf8) continue;
        for (uint8_t sd = 0u; sd < 4u; ++sd) {
            const heading4 side = static_cast<heading4>(sd);
            if (sd == 2u || sd == 3u) continue;  // each inner edge once (E and N of its cell)
            if (m.edge(cc, rr, side) != edge_state::unknown) continue;
            uint8_t nc = 0u, nr = 0u;
            if (!maze_model::neighbour(cc, rr, side, nc, nr)) continue;
            const uint8_t j = maze_model::index(nc, nr);
            bool matters = maybe_dead_end(m, cc, rr) || maybe_dead_end(m, nc, nr);
            if (!matters && path_question) matters = on_shortest(de, dx, i, j, l_opt);
            if (!matters && any_far) {
                for (uint8_t t = 0u; t < k_cells && !matters; ++t) {
                    if (needed_far[t]) matters = on_shortest(d_rob, w.far_d[t], i, j, d_rob[t]);
                }
            }
            if (!matters) continue;
            const bool ri = reachable(i), rj = reachable(j);
            if (!ri && !rj) {
                out.complete = false;  // behind other unknown edges: they come first
                continue;
            }
            stop s{};
            s.read = false;
            for (uint8_t e = 0u; e < 2u; ++e) {
                const uint8_t cell = (e == 0u) ? i : j;
                if (!((e == 0u) ? ri : rj)) continue;
                for (uint8_t k = 0u; k < 4u; ++k) s.states[s.n_states++] = state_of(cell, static_cast<heading4>(k));
            }
            s.tc = static_cast<uint8_t>(s.states[0] / 4u % maze_model::k_cols);
            s.tr = static_cast<uint8_t>(s.states[0] / 4u / maze_model::k_cols);
            // On the robot's own cell: look now (turn least so a side sonar faces it).
            const heading4 own_side = (i == maze_model::index(c, r)) ? side : reverse(side);
            if (i == maze_model::index(c, r) || j == maze_model::index(c, r)) {
                const bool side_on = h == turn_left(own_side) || h == turn_right(own_side);
                const uint16_t turn = side_on ? 0u : k_turn_units;
                if (turn < here_turn) {
                    here_turn = turn;
                    here_look = true;
                    here_side = static_cast<uint8_t>(own_side);
                }
                continue;
            }
            add_stop(s);
        }
    }
    // Cells that could still be dead ends but cannot be reached yet: stops too (reached through unknown edges in the
    // plan), so the tour sees the work behind each opening and finishes a region before it leaves it.
    for (uint8_t i = 0u; i < k_cells; ++i) {
        if (!needed_far[i] || i == exit_i) continue;
        stop s{};
        s.far = true;
        for (uint8_t k = 0u; k < 4u; ++k) s.states[s.n_states++] = state_of(i, static_cast<heading4>(k));
        s.tc = i % maze_model::k_cols;
        s.tr = i / maze_model::k_cols;
        add_stop(s);
    }
    if (here_look) {
        const heading4 side = static_cast<heading4>(here_side);
        out.action = explore_action::look;
        out.dir = (h == turn_left(side) || h == turn_right(side)) ? h : turn_left(side);
        out.edge_c = c;
        out.edge_r = r;
        out.edge_side = side;
        return out;
    }
    out.stops = n;
    if (n == 0u) {  // done: the first step of the cheapest known route to the exit cell (none: already there)
        stop goal{};
        for (uint8_t k = 0u; k < 4u; ++k) goal.states[goal.n_states++] = state_of(exit_i, static_cast<heading4>(k));
        uint8_t at = 0u;
        out.target_c = k_exit_c;
        out.target_r = k_exit_r;
        if (here_cell_is(c, r, exit_i)) return out;
        out.exit_route = arrive(d0, goal, &at) != k_inf && first_move(parent, at, out.dir);
        return out;
    }

    // Stop-to-stop costs; row/column n = the start (row) and the exit (column: facing +x there to leave).
    stop exit_stop{};
    exit_stop.states[exit_stop.n_states++] = state_of(exit_i, heading4::east);
    for (uint8_t a = 0u; a <= n; ++a) {
        uint16_t dist[k_states];
        const uint16_t* da = d0;
        if (a < n) {
            dijkstra(m, stops[a].states, stops[a].n_states, true, dist, nullptr);
            da = dist;
        }
        for (uint8_t b = 0u; b < n; ++b) {
            w.d[a][b] = (a == b) ? 0u : arrive(da, stops[b]);  // row n (the start): known-open only, far = never
        }
        uint16_t to_exit = arrive(da, exit_stop);
        if (to_exit == k_inf) {  // the start, exit not reachable through known edges yet: optimistic from here
            uint16_t opt[k_states];
            dijkstra(m, &s0, 1u, true, opt, nullptr);
            to_exit = arrive(opt, exit_stop);
            if (to_exit == k_inf) to_exit = static_cast<uint16_t>(k_cells * k_cell_units);
        }
        w.d[a][n] = to_exit;
    }

    // The best tour for each stop the robot can drive to first; the cheapest wins, but the stop chosen last time is
    // kept while its tour costs at most k_commit_units more (plans that differ by a turn or two would otherwise flip
    // every cell: back and forth).
    uint8_t first = 0u;
    uint32_t best_cost = 0xFFFFFFFFu;
    uint32_t commit_cost = 0xFFFFFFFFu;
    uint8_t commit_i = 0u;
    const bool exact = n <= k_tour_exact_max;
    out.exact = exact;
    const uint16_t all = static_cast<uint16_t>((1u << (exact ? n : 0u)) - 1u);
    if (exact) {
        // Held-Karp backwards: f[S][i] = cheapest from stop i through every stop in S, then to the exit.
        for (uint16_t set = 0u; set <= all; ++set) {
            for (uint8_t i = 0u; i < n; ++i) {
                if ((set >> i) & 1u) continue;
                if (set == 0u) {
                    w.f[0][i] = w.d[i][n];
                    continue;
                }
                uint16_t b = k_inf;
                for (uint8_t j = 0u; j < n; ++j) {
                    if (!((set >> j) & 1u)) continue;
                    const uint16_t v = sat_add(w.d[i][j], w.f[set & ~(1u << j)][j]);
                    if (v < b) b = v;
                }
                w.f[set][i] = b;
            }
        }
    }
    for (uint8_t j = 0u; j < n; ++j) {
        if (w.d[n][j] == k_inf) continue;  // not reachable now (far stops)
        uint32_t v = 0u;
        if (exact) {
            v = sat_add(w.d[n][j], w.f[all & ~(1u << j)][j]);
        } else {
            uint8_t order[k_tour_max_stops];
            v = tour_from(w, n, j, order);
        }
        if (v < best_cost) {
            best_cost = v;
            first = j;
        }
        if (stop_key(stops[j]) == w.commit_key) {
            commit_cost = v;
            commit_i = j;
        }
    }
    if (best_cost == 0xFFFFFFFFu) {  // nothing reachable: stop
        out.complete = false;
        return out;
    }
    if (commit_cost != 0xFFFFFFFFu && commit_cost <= best_cost + k_commit_units) {
        first = commit_i;
        best_cost = commit_cost;
    }
#ifdef EXPLORER_DEBUG
    for (uint8_t i = 0u; i < n; ++i) {
        std::printf("    stop %u %s key %04x cells", i, stops[i].read ? "read" : stops[i].far ? "far " : "look",
                    stop_key(stops[i]));
        for (uint8_t k = 0u; k < stops[i].n_states; k += 4u) std::printf(" %u,%u", stops[i].states[k] / 4u % 4u, stops[i].states[k] / 16u);
        std::printf("  from start %u to exit %u%s\n", w.d[n][i], w.d[i][n], i == first ? "  <- first" : "");
    }
    std::printf("    commit was %04x\n", w.commit_key);
#endif
    w.commit_key = stop_key(stops[first]);
    out.tour_units = static_cast<uint16_t>((best_cost > 0xFFFFu) ? 0xFFFFu : best_cost);

    const stop& s = stops[first];
    uint8_t at = 0u;
    (void)arrive(d0, s, &at);
    out.target_c = s.tc;
    out.target_r = s.tr;
    const uint8_t here_cell = maze_model::index(c, r);
    if (s.read && at / 4u == here_cell) {
        out.action = explore_action::read;
        out.dir = static_cast<heading4>(at % 4u);  // CTRL turns first if it is not facing in yet
        return out;
    }
    heading4 dir = h;
    if (!first_move(parent, at, dir)) {
        out.complete = false;  // cannot happen: a reachable stop away from here has a move
        return out;
    }
    out.action = explore_action::move;
    out.dir = dir;
    return out;
}

}  // namespace perabot::planning
