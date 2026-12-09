#include "line_events.h"

#include "geometry.h"
#include "tuning.h"

namespace perabot::perception {

namespace tuning = config::tuning;
namespace geometry = config::geometry;

namespace {

constexpr uint8_t k_left_ch = geometry::qtr_ch1_on_left ? 0u : static_cast<uint8_t>(k_line_ch - 1u);
constexpr uint8_t k_right_ch = geometry::qtr_ch1_on_left ? static_cast<uint8_t>(k_line_ch - 1u) : 0u;

struct read_shape {
    uint8_t n;
    bool left;
    bool right;
    bool wide;
};

read_shape shape(uint8_t mask) noexcept {
    read_shape s{};
    for (uint8_t i = 0u; i < k_line_ch; ++i) s.n = static_cast<uint8_t>(s.n + ((mask >> i) & 1u));
    s.left = ((mask >> k_left_ch) & 1u) != 0u;
    s.right = ((mask >> k_right_ch) & 1u) != 0u;
    s.wide = s.n >= tuning::qtr_wide_channels && (s.left || s.right);
    return s;
}

}  // namespace

uint8_t line_dark_mask(const float norm[k_line_ch]) noexcept {
    uint8_t m = 0u;
    for (uint8_t i = 0u; i < k_line_ch; ++i) {
        if (norm[i] > tuning::qtr_dark_frac) m = static_cast<uint8_t>(m | (1u << i));
    }
    return m;
}

void line_mask_text(uint8_t mask, char out[k_line_ch + 1]) noexcept {
    for (uint8_t k = 0u; k < k_line_ch; ++k) {  // k = 0 is the robot's leftmost channel
        const uint8_t i = geometry::qtr_ch1_on_left ? k : static_cast<uint8_t>(k_line_ch - 1u - k);
        out[k] = ((mask >> i) & 1u) != 0u ? '#' : '.';
    }
    out[k_line_ch] = '\0';
}

bool line_narrow(const float norm[k_line_ch]) noexcept {
    const read_shape s = shape(line_dark_mask(norm));
    return s.n > 0u && !s.wide;
}

void line_events::reset(float travel_m) noexcept {
    state_ = state::follow;
    d0_m_ = travel_m;
    last_wide_m_ = travel_m;
    left_ = false;
    right_ = false;
    confirmed_ = false;
    expect_square_ = false;
    alike_ = false;
    alike_d0_m_ = travel_m;
    hint_l_last_m_ = -1.0f;
    hint_l_first_m_ = -1.0f;
    hint_r_last_m_ = -1.0f;
    hint_r_first_m_ = -1.0f;
}

line_event line_events::update(const float norm[k_line_ch], float travel_m) noexcept {
    line_event ev{};
    const uint8_t mask = line_dark_mask(norm);
    const read_shape s = shape(mask);
    ev.dark_mask = mask;
    float lo = 1.0f;
    float hi = 0.0f;
    float sum = 0.0f;
    for (uint8_t i = 0u; i < k_line_ch; ++i) {
        lo = (norm[i] < lo) ? norm[i] : lo;
        hi = (norm[i] > hi) ? norm[i] : hi;
        sum += norm[i];
    }
    ev.mean = sum / static_cast<float>(k_line_ch);

    if (state_ == state::done) return ev;
    if (expect_square_) {  // first: the square edge must not wait for the end / area lengths
        const bool alike = hi - lo < tuning::qtr_square_spread;
        if (!alike) {
            alike_ = false;
        } else if (!alike_) {
            alike_ = true;
            alike_d0_m_ = travel_m;
        }
        if (alike_ && travel_m - alike_d0_m_ >= tuning::line_square_confirm_m) {
            ev.kind = line_event_kind::square;
            ev.start_d_m = alike_d0_m_;
            state_ = state::done;
            return ev;
        }
    }

    // Branch hints: a side reached by a dark run too short to be "wide" (the line off-centre toward the branch).
    if (s.n >= tuning::qtr_hint_channels && s.left != s.right) {
        float& last = s.left ? hint_l_last_m_ : hint_r_last_m_;
        float& first = s.left ? hint_l_first_m_ : hint_r_first_m_;
        if (last < 0.0f || travel_m - last > 0.010f) first = travel_m;  // a new streak
        last = travel_m;
    }

    if (state_ == state::white) {
        if (s.n == 0u) {
            if (travel_m - d0_m_ >= tuning::line_end_white_m) {
                const bool l = hint_l_last_m_ >= 0.0f && d0_m_ - hint_l_last_m_ <= tuning::line_hint_memory_m;
                const bool r = hint_r_last_m_ >= 0.0f && d0_m_ - hint_r_last_m_ <= tuning::line_hint_memory_m;
                if (l || r) {  // the line went off to a side and ended: a corner / T, not an end
                    ev.kind = line_event_kind::junction;
                    ev.left = l;
                    ev.right = r;
                    ev.straight = false;
                    const float fl = l ? hint_l_first_m_ : 1e9f;
                    const float fr = r ? hint_r_first_m_ : 1e9f;
                    ev.start_d_m = (fl < fr) ? fl : fr;
                } else {
                    ev.kind = line_event_kind::end;
                    ev.start_d_m = d0_m_;
                }
                state_ = state::done;
            }
            return ev;
        }
        state_ = state::follow;  // the line is back: handle this read as a normal one
    }

    switch (state_) {
        case state::follow:
            if (s.wide) {
                state_ = state::wide_seen;
                d0_m_ = travel_m;
                last_wide_m_ = travel_m;
                left_ = s.left;
                right_ = s.right;
                confirmed_ = false;
            } else if (s.n == 0u) {
                state_ = state::white;
                d0_m_ = travel_m;
            }
            break;
        case state::wide_seen:
            if (s.wide) {
                left_ = left_ || s.left;
                right_ = right_ || s.right;
                last_wide_m_ = travel_m;
                if (travel_m - d0_m_ >= tuning::line_jct_open_m) confirmed_ = true;
                if (travel_m - d0_m_ >= tuning::line_jct_area_m) {
                    ev.kind = line_event_kind::area;
                    ev.left = left_;
                    ev.right = right_;
                    ev.start_d_m = d0_m_;
                    state_ = state::done;
                }
            } else if (!confirmed_) {  // one noisy read (or a skewed edge): not a junction
                state_ = (s.n == 0u) ? state::white : state::follow;
                d0_m_ = travel_m;
            } else {
                state_ = state::after;
            }
            break;
        case state::after:
            if (s.wide) {  // still the crossing (a skewed approach): it ends later
                left_ = left_ || s.left;
                right_ = right_ || s.right;
                last_wide_m_ = travel_m;
            } else if (travel_m - last_wide_m_ >= tuning::line_jct_after_m) {
                ev.kind = line_event_kind::junction;
                ev.left = left_;
                ev.right = right_;
                ev.straight = s.n > 0u;
                ev.start_d_m = d0_m_;
                state_ = state::done;
            }
            break;
        case state::white:
        case state::done:
            break;
    }
    return ev;
}

}  // namespace perabot::perception
