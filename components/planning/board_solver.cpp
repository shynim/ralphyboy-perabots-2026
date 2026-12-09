#include "board_solver.h"

namespace perabot::planning {

namespace {

// k_layout[row][col], rows from the entrance (near first), cols left to right.
constexpr uint8_t k_layout[3][3] = {{6u, 1u, 8u}, {7u, 5u, 3u}, {2u, 9u, 4u}};

bool valid_pos(uint8_t p) noexcept { return p >= 1u && p <= 9u; }

struct writer {
    board_op* out;
    size_t max;
    size_t n;
    bool ok;
    void add(board_op_kind k, char a, char meas = 0) noexcept {
        if (n >= max) {
            ok = false;
            return;
        }
        out[n++] = board_op{k, a, meas};
    }
};

}  // namespace

void board_pos_cell(uint8_t pos, uint8_t& col, uint8_t& row) noexcept {
    col = 0u;
    row = 0u;
    for (uint8_t r = 0u; r < 3u; ++r) {
        for (uint8_t c = 0u; c < 3u; ++c) {
            if (k_layout[r][c] == pos) {
                col = c;
                row = r;
            }
        }
    }
}

board_solution board_solve(const board_clues& c) noexcept {
    board_solution s{};
    s.why = "ok";
    const uint8_t p[4] = {c.blue_tiles, c.green_tiles, c.right_turns, c.left_turns};
    for (uint8_t i = 0u; i < 4u; ++i) {
        if (!valid_pos(p[i])) {
            s.why = "a clue is not 1-9";
            return s;
        }
        for (uint8_t j = 0u; j < i; ++j) {
            if (p[i] == p[j]) {
                s.why = "two clues share a cell";
                return s;
            }
        }
    }
    if (c.blue_tiles == c.green_tiles) {
        s.why = "blue = green tiles: no side";
        return s;
    }
    s.blue_side = c.blue_tiles > c.green_tiles;
    // Cylinders: blue tiles, right turns. Cubes: green tiles, left turns.
    s.ours[0] = s.blue_side ? c.blue_tiles : c.green_tiles;
    s.ours[1] = s.blue_side ? c.right_turns : c.left_turns;
    s.theirs[0] = s.blue_side ? c.green_tiles : c.blue_tiles;
    s.theirs[1] = s.blue_side ? c.left_turns : c.right_turns;
    const int w = 15 - static_cast<int>(s.ours[0]) - static_cast<int>(s.ours[1]);
    if (w < 1 || w > 9) {
        s.why = "our two are on no line";
        return s;
    }
    s.win = static_cast<uint8_t>(w);
    for (uint8_t i = 0u; i < 4u; ++i) {
        if (p[i] == s.win) {
            s.why = "winning cell is taken";
            return s;
        }
    }
    board_pos_cell(s.win, s.col, s.row);
    s.ok = true;
    return s;
}

size_t board_program(const board_solution& s, bool green_left, board_op* out, size_t max) noexcept {
    writer w{out, max, 0u, true};
    if (!s.ok) return 0u;
    // Collection: the piece's branch (lowercase = approach + pickup), then back to the crossing and on to the board.
    const bool piece_left = s.blue_side ? !green_left : green_left;
    w.add(board_op_kind::jct, piece_left ? 'l' : 'r');
    w.add(board_op_kind::jct, piece_left ? 'L' : 'R');  // coming back out of that branch, the board is that way
    // Board T (the near edge's midpoint): to grid line x1 (cols 0, 1) or x2 (col 2); that leg = half a cell width.
    const bool via_x1 = s.col <= 1u;
    w.add(board_op_kind::jct, via_x1 ? 'L' : 'R');
    w.add(board_op_kind::jct, via_x1 ? 'R' : 'L', 'w');  // at (x, y0): turn away from the entrance
    // Up to the line on the cell's far side, y(row + 1): cross the lines before it; the first junction ends a depth.
    const uint8_t line = static_cast<uint8_t>(s.row + 1u);
    for (uint8_t y = 1u; y < line; ++y) w.add(board_op_kind::jct, 'S', y == 1u ? 'd' : 0);
    // Heading away from the entrance: the target column is left (west) from x1 for col 0, else right (east).
    const bool go_west = s.col == 0u;
    w.add(board_op_kind::jct, go_west ? 'L' : 'R', line == 1u ? 'd' : 0);
    w.add(board_op_kind::dist, '-');
    w.add(board_op_kind::turn, go_west ? 'R' : 'L');  // face away from the entrance: the cell is behind
    w.add(board_op_kind::place, 'P');
    // Out. Standing on y(line) at the column's midpoint, facing away from the entrance.
    if (line == 3u && s.col == 1u) {  // on the exit T already, its line straight ahead
        w.add(board_op_kind::end, 'E');
        return w.ok ? w.n : 0u;
    }
    if (line == 3u) {  // on the far edge: along it to the exit T (over x1 / x2), then out
        const bool east = s.col == 0u;
        w.add(board_op_kind::turn, east ? 'R' : 'L');
        w.add(board_op_kind::jct, 'S');              // (x1 or x2, y3): straight on
        w.add(board_op_kind::jct, east ? 'L' : 'R');  // the exit T: its line is away from the entrance
        w.add(board_op_kind::end, 'E');
        return w.ok ? w.n : 0u;
    }
    // Back to the column's grid line (x1 for cols 0-1, x2 for col 2), up it to the far edge, to the exit T, out.
    const bool east = s.col == 0u;  // col 0: x1 is east; cols 1 (x1) and 2 (x2) are west
    w.add(board_op_kind::turn, east ? 'R' : 'L');
    w.add(board_op_kind::jct, east ? 'L' : 'R');  // at (x, y(line)): away from the entrance
    for (uint8_t y = static_cast<uint8_t>(line + 1u); y < 3u; ++y) w.add(board_op_kind::jct, 'S');
    const bool at_x1 = s.col <= 1u;
    w.add(board_op_kind::jct, at_x1 ? 'R' : 'L');  // (x, y3): toward the middle
    w.add(board_op_kind::jct, at_x1 ? 'L' : 'R');  // the exit T
    w.add(board_op_kind::end, 'E');
    return w.ok ? w.n : 0u;
}

void board_program_text(const board_op* ops, size_t n, char* out, size_t out_len) noexcept {
    size_t k = 0u;
    for (size_t i = 0u; i < n && k + 3u < out_len; ++i) {
        switch (ops[i].kind) {
            case board_op_kind::jct: out[k++] = ops[i].a; break;
            case board_op_kind::dist: out[k++] = '-'; break;
            case board_op_kind::turn:
                out[k++] = 't';
                out[k++] = ops[i].a;
                break;
            case board_op_kind::place: out[k++] = 'P'; break;
            case board_op_kind::end: out[k++] = 'E'; break;
        }
    }
    if (out_len > 0u) out[(k < out_len) ? k : out_len - 1u] = '\0';
}

}  // namespace perabot::planning
