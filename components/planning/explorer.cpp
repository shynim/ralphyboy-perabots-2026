#include "explorer.h"

#include "turns.h"

namespace perabot::planning {

namespace {
constexpr uint8_t k_entry_c = config::geometry::maze_entry_col;
constexpr uint8_t k_entry_r = config::geometry::maze_entry_row;
constexpr uint8_t k_exit_c = config::geometry::maze_exit_col;
constexpr uint8_t k_exit_r = config::geometry::maze_exit_row;
constexpr uint8_t k_inf = maze_model::k_unreachable;

bool is_door_cell(uint8_t c, uint8_t r) noexcept {
    return (c == k_entry_c && r == k_entry_r) || (c == k_exit_c && r == k_exit_r);
}

// Cost of driving the known-open route to (tc, tr): cells + k_turn_cost per 90 deg (the first turn too).
bool route_cost(const maze_model& m, uint8_t c, uint8_t r, heading4 h, uint8_t tc, uint8_t tr, float& cost,
                heading4& first) noexcept {
    maze_path p{};
    if (!shortest_path(m, c, r, h, tc, tr, false, p)) return false;
    cost = static_cast<float>(p.n - 1u);
    first = h;
    heading4 in = h;
    for (uint8_t i = 0u; i + 1u < p.n; ++i) {
        const heading4 out = step_heading(p.c[i], p.r[i], p.c[i + 1u], p.r[i + 1u]);
        if (i == 0u) first = out;
        const uint8_t d = static_cast<uint8_t>((static_cast<uint8_t>(out) + 4u - static_cast<uint8_t>(in)) & 3u);
        cost += k_turn_cost * static_cast<float>((d == 2u) ? 2u : (d == 0u) ? 0u : 1u);
        in = out;
    }
    return true;
}

// The heading to look at an edge on side `side` of the robot's cell with a side sonar: perpendicular to the edge's
// normal, the one nearer the current heading.
heading4 look_heading(heading4 h, heading4 side) noexcept {
    const heading4 a = turn_left(side);
    const heading4 b = turn_right(side);
    if (h == a || h == b) return h;
    return a;  // h is along the normal (facing it or away): a 90 deg turn either way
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
    float cost = 0.0f;
    return route_cost(m, c, r, h, tc, tr, cost, dir) && !(c == tc && r == tr);
}

explore_step explore_next(const maze_model& m, uint8_t c, uint8_t r, heading4 h) noexcept {
    explore_step out{};
    out.action = explore_action::done;
    out.dir = h;
    out.target_c = c;
    out.target_r = r;
    out.complete = true;

    // Which cells matter: reachable at all (unknown edges taken open, from the robot).
    uint8_t d_opt_robot[maze_model::k_cells];
    m.distances(c, r, true, d_opt_robot);
    // The shortest path question: optimistic vs pessimistic length entry -> exit.
    uint8_t de[maze_model::k_cells];
    uint8_t dx[maze_model::k_cells];
    m.distances(k_entry_c, k_entry_r, true, de);
    m.distances(k_exit_c, k_exit_r, true, dx);
    uint8_t dp[maze_model::k_cells];
    m.distances(k_entry_c, k_entry_r, false, dp);
    const uint8_t l_opt = de[maze_model::index(k_exit_c, k_exit_r)];
    const uint8_t l_pess = dp[maze_model::index(k_exit_c, k_exit_r)];
    const bool path_open_question = l_opt != k_inf && l_opt < l_pess;

    float best = 1e9f;
    for (uint8_t rr = 0u; rr < maze_model::k_rows; ++rr) {
        for (uint8_t cc = 0u; cc < maze_model::k_cols; ++cc) {
            const uint8_t i = maze_model::index(cc, rr);
            if (d_opt_robot[i] == k_inf) continue;
            // A known dead end not visited: enter it from its opening.
            if (m.dead_end(cc, rr) && !is_door_cell(cc, rr) && !m.visited(cc, rr)) {
                for (uint8_t s = 0u; s < 4u; ++s) {
                    const heading4 side = static_cast<heading4>(s);
                    if (m.edge(cc, rr, side) != edge_state::open) continue;
                    uint8_t nc = 0u, nr = 0u;
                    if (!maze_model::neighbour(cc, rr, side, nc, nr)) continue;
                    float cost = 0.0f;
                    heading4 first = h;
                    if (!route_cost(m, c, r, h, nc, nr, cost, first)) {
                        out.complete = false;
                        continue;
                    }
                    cost += 1.0f;
                    if (cost < best) {
                        best = cost;
                        const bool here = nc == c && nr == r;
                        out.action = here ? explore_action::read : explore_action::move;
                        out.dir = here ? reverse(side) : first;
                        out.target_c = cc;
                        out.target_r = rr;
                    }
                }
                continue;
            }
            // Unknown edges that matter: of a cell that could still be a dead end, or on an optimistic shortest path.
            for (uint8_t s = 0u; s < 4u; ++s) {
                const heading4 side = static_cast<heading4>(s);
                if (m.edge(cc, rr, side) != edge_state::unknown) continue;
                uint8_t nc = 0u, nr = 0u;
                if (!maze_model::neighbour(cc, rr, side, nc, nr)) continue;
                const uint8_t j = maze_model::index(nc, nr);
                bool matters = maybe_dead_end(m, cc, rr) || (d_opt_robot[j] != k_inf && maybe_dead_end(m, nc, nr));
                if (!matters && path_open_question) {
                    matters = (de[i] != k_inf && dx[j] != k_inf && de[i] + 1u + dx[j] == l_opt) ||
                              (de[j] != k_inf && dx[i] != k_inf && de[j] + 1u + dx[i] == l_opt);
                }
                if (!matters) continue;
                // Look from either cell of the edge that can be reached through known-open edges.
                const uint8_t ends_c[2] = {cc, nc};
                const uint8_t ends_r[2] = {rr, nr};
                for (uint8_t e = 0u; e < 2u; ++e) {
                    float cost = 0.0f;
                    heading4 first = h;
                    if (!route_cost(m, c, r, h, ends_c[e], ends_r[e], cost, first)) {
                        out.complete = false;
                        continue;
                    }
                    const heading4 edge_side = (e == 0u) ? side : reverse(side);
                    const bool here = ends_c[e] == c && ends_r[e] == r;
                    if (here) {
                        const heading4 lh = look_heading(h, edge_side);
                        cost += (lh == h) ? 0.0f : k_turn_cost;
                    }
                    if (cost < best) {
                        best = cost;
                        out.action = here ? explore_action::look : explore_action::move;
                        out.dir = here ? look_heading(h, edge_side) : first;
                        out.target_c = ends_c[e];
                        out.target_r = ends_r[e];
                        out.edge_c = ends_c[e];
                        out.edge_r = ends_r[e];
                        out.edge_side = edge_side;
                    }
                }
            }
        }
    }
    if (best < 1e9f) out.complete = true;  // something to do: "complete" only means anything when done
    return out;
}

}  // namespace perabot::planning
