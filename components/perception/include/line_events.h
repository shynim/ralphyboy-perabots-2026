#pragma once

#include <cstdint>

#include "line_position.h"

namespace perabot::perception {

// Task 3: junctions and line ends from the QTR row while following a line. Topology only (the home board's lengths
// differ from the rulebook): distances are the robot's own travel (encoders), passed in with every read.
//   wide   = >= qtr_wide_channels dark AND an end channel dark (a branch reaches the array's edge)
//   junction: wide for >= line_jct_open_m; left / right = which ends were dark while wide; then, line_jct_after_m
//             past the last wide read: a narrow line ahead = straight. Corner = one side, no straight.
//   area:  wide for >= line_jct_area_m (a coloured square under the row, not a 2 cm line)
//   end:   all white for >= line_end_white_m; but if an end channel was dark with >= qtr_hint_channels dark within
//          line_hint_memory_m before the white (a branch seen off-centre, too few channels for "wide"): a junction to
//          that side (no straight) at the hint's start
// start_d_m = travel where it began (the near edge of the crossing line / the first white read), at the QTR row.
//   square (only with expect_square on, a piece approach): all 8 channels alike (white, colour or dark) for
//          line_square_confirm_m: the line ran into the collection square. No crossing line on that branch.
enum class line_event_kind : uint8_t { none = 0, junction = 1, area = 2, end = 3, square = 4 };

struct line_event {
    line_event_kind kind;
    bool left;
    bool right;
    bool straight;
    float start_d_m;
    uint8_t dark_mask;  // bit i = channel i dark, at the event (pattern for the log)
    float mean;         // mean calibrated read at the event (0 white .. 1 black): what the square looks like
};

// Dark bits of one read, left to right (geometry::qtr_ch1_on_left), as text "##......" (9 bytes with the 0).
uint8_t line_dark_mask(const float norm[k_line_ch]) noexcept;
void line_mask_text(uint8_t mask, char out[k_line_ch + 1]) noexcept;

// What the follower may steer on this read: a narrow line (not wide, not white).
bool line_narrow(const float norm[k_line_ch]) noexcept;

class line_events {
public:
    void reset(float travel_m) noexcept;  // forget everything; reads from travel_m on count (expect_square off)
    void expect_square(bool on) noexcept { expect_square_ = on; }
    // One QTR read; returns an event once (kind none otherwise). After an event, call reset before the next.
    line_event update(const float norm[k_line_ch], float travel_m) noexcept;
    bool busy() const noexcept { return state_ != state::follow; }  // inside a junction / white stretch

private:
    enum class state : uint8_t { follow, wide_seen, after, white, done };
    state state_{state::follow};
    float d0_m_{0.0f};       // wide / white began
    float last_wide_m_{0.0f};
    bool left_{false};
    bool right_{false};
    bool confirmed_{false};
    bool expect_square_{false};
    bool alike_{false};
    float alike_d0_m_{0.0f};
    // Branch hints (a side reached with >= qtr_hint_channels dark): last read, and the start of that streak.
    float hint_l_last_m_{-1.0f};
    float hint_l_first_m_{-1.0f};
    float hint_r_last_m_{-1.0f};
    float hint_r_first_m_{-1.0f};
};

}  // namespace perabot::perception
