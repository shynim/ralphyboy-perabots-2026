#pragma once

#include <cstddef>
#include <cstdint>

namespace perabot::planning {

// Trial 3, the Nine-Point Board (rulebook pp. 12-14). Cells seen from the entrance: col 0 left .. 2 right, row 0
// near .. 2 far. Numbering (magic square, 1 = near middle, 6 = near left; checked on figure 1):
//   far  2 9 4
//   mid  7 5 3
//   near 6 1 8
// Clues: blue tiles = cylinder 1, green tiles = cube 1, right turns = cylinder 2, left turns = cube 2. Side = the
// colour with more tiles; the winning cell = 15 - our two (every line of a 3x3 magic square sums to 15).
struct board_clues {
    uint8_t blue_tiles;
    uint8_t green_tiles;
    uint8_t right_turns;
    uint8_t left_turns;
};

struct board_solution {
    bool ok;
    bool blue_side;      // we place a blue cylinder (else a green cube)
    uint8_t ours[2];     // positions of our side's pieces
    uint8_t theirs[2];
    uint8_t win;         // position to place
    uint8_t col;         // its cell
    uint8_t row;
    const char* why;     // !ok: the reason (short, for the log)
};

void board_pos_cell(uint8_t pos, uint8_t& col, uint8_t& row) noexcept;  // pos 1..9
board_solution board_solve(const board_clues& c) noexcept;

// The run as a list of line moves, from the line before the collection crossing (heading toward the board):
//   jct a   follow; at the next junction with more than one way: a = L R S B (lowercase = that way, then a slow
//           approach to a piece and the pickup). meas 'w' / 'd': this junction ends a half cell width / one cell
//           depth leg (measured: the home board's lengths differ).
//   dist    follow, junctions ignored, stop after half a cell width (to a cell edge's midpoint)
//   turn a  turn on the spot (L R)
//   place   reverse half a cell depth (- grip depth) into the cell behind, put the piece down, drive back
//   end     follow to the END square, stop inside it
// Route: board T -> along the near edge to grid line x1 (cols 0-1) or x2 (col 2) -> up it to the line on the cell's
// far side -> its midpoint -> face away from the entrance -> reverse into the cell. Out: back to x1 / x2, up to the
// far edge, to the exit T, out to END. Pieces stand at cell centres: lines keep >= 15 cm from them.
enum class board_op_kind : uint8_t { jct = 0, dist = 1, turn = 2, place = 3, end = 4 };
struct board_op {
    board_op_kind kind;
    char a;
    char meas;  // jct: 'w' / 'd' / 0
};
inline constexpr size_t k_board_ops_max = 24u;
// green_left: at the collection crossing (heading to the board) the green cube's square is on the left.
size_t board_program(const board_solution& s, bool green_left, board_op* out, size_t max) noexcept;
// The program for the log: jct = its letter, dist '-', turn 't' + its letter, place 'P', end 'E'.
void board_program_text(const board_op* ops, size_t n, char* out, size_t out_len) noexcept;

}  // namespace perabot::planning
