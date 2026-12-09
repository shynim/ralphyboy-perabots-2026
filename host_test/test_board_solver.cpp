// Trial 3 board solver: numbering, side, winning cell, and the line program for every cell.
#include <cassert>
#include <cstdio>
#include <cstring>

#include "board_solver.h"

using namespace perabot::planning;

namespace {

void test_layout() {
    // Every row, column and diagonal sums to 15; 1 = near middle, 6 = near left (rulebook).
    uint8_t g[3][3];
    for (uint8_t p = 1u; p <= 9u; ++p) {
        uint8_t c, r;
        board_pos_cell(p, c, r);
        g[r][c] = p;
    }
    assert(g[0][1] == 1u && g[0][0] == 6u);
    for (int i = 0; i < 3; ++i) {
        assert(g[i][0] + g[i][1] + g[i][2] == 15);
        assert(g[0][i] + g[1][i] + g[2][i] == 15);
    }
    assert(g[0][0] + g[1][1] + g[2][2] == 15 && g[0][2] + g[1][1] + g[2][0] == 15);
}

void test_solve() {
    // Figure 1: 3 blue, 2 green, 5 right, 4 left -> blue side (3, 5) -> 7, the middle row's left cell.
    board_solution s = board_solve({3u, 2u, 5u, 4u});
    assert(s.ok && s.blue_side && s.win == 7u && s.col == 0u && s.row == 1u);
    s = board_solve({2u, 4u, 9u, 6u});  // green side (4, 6) -> 5
    assert(s.ok && !s.blue_side && s.win == 5u);
    assert(!board_solve({3u, 3u, 5u, 4u}).ok);   // two clues in one cell
    assert(!board_solve({3u, 2u, 0u, 4u}).ok);   // not 1-9
    assert(!board_solve({7u, 2u, 3u, 5u}).ok);   // blue (7, 3) -> 5: taken by a cube
    assert(!board_solve({9u, 2u, 8u, 4u}).ok);   // blue (9, 8): no line
}

void test_programs() {
    board_op ops[k_board_ops_max];
    char t[48];
    board_solution s = board_solve({3u, 2u, 5u, 4u});
    size_t n = board_program(s, true, ops, k_board_ops_max);
    board_program_text(ops, n, t, sizeof(t));
    std::printf("win 7: %s\n", t);
    assert(std::strcmp(t, "rRLRSL-tRPtRLRLE") == 0);
    // Every cell: a program that fits, one place, ends at END; turns only L / R.
    for (uint8_t p = 1u; p <= 9u; ++p) {
        board_solution f{};
        f.ok = true;
        f.blue_side = true;
        f.win = p;
        board_pos_cell(p, f.col, f.row);
        n = board_program(f, true, ops, k_board_ops_max);
        assert(n > 0u && ops[n - 1u].kind == board_op_kind::end);
        int places = 0, w = 0, d = 0;
        for (size_t i = 0u; i < n; ++i) {
            places += ops[i].kind == board_op_kind::place;
            w += ops[i].meas == 'w';
            d += ops[i].meas == 'd';
        }
        assert(places == 1 && w == 1 && d == 1);
        board_program_text(ops, n, t, sizeof(t));
        std::printf("win %u (c%u r%u): %s\n", p, f.col, f.row, t);
    }
}

}  // namespace

int main() {
    test_layout();
    test_solve();
    test_programs();
    std::printf("test_board_solver: all passed\n");
    return 0;
}
