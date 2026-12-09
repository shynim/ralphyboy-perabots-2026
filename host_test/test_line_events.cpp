// Task 3 step 1: line_events (junctions / ends from QTR dark patterns) and the follow_line primitive.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "geometry.h"
#include "line_events.h"
#include "primitives.h"

using namespace perabot;
using perception::k_line_ch;
using perception::line_event;
using perception::line_event_kind;

namespace {

// "..##...." left to right (robot's view) -> calibrated norm per channel index.
void pattern(const char* p, float norm[k_line_ch]) {
    for (uint8_t k = 0u; k < k_line_ch; ++k) {
        const uint8_t i = config::geometry::qtr_ch1_on_left ? k : static_cast<uint8_t>(k_line_ch - 1u - k);
        norm[i] = (p[k] == '#') ? 0.95f : 0.02f;
    }
}

struct leg {
    const char* p;
    int mm;
};

// Reads every 0.75 mm (0.15 m/s, 5 ms). The first event, or all (reset after each, as CTRL does for S).
std::vector<line_event> run(const std::vector<leg>& legs, bool keep_going = false) {
    perception::line_events ev;
    ev.reset(0.0f);
    std::vector<line_event> out;
    float d = 0.0f;
    for (const leg& l : legs) {
        const float end = d + static_cast<float>(l.mm) * 0.001f;
        float norm[k_line_ch];
        pattern(l.p, norm);
        while (d < end) {
            const line_event e = ev.update(norm, d);
            if (e.kind != line_event_kind::none) {
                out.push_back(e);
                if (!keep_going) return out;  // CTRL stops on it (or drives on over a crossing: keep_going)
                ev.reset(d);
            }
            d += 0.00075f;
        }
    }
    return out;
}

constexpr const char* k_line = "...##...";
constexpr const char* k_full = "########";
constexpr const char* k_left = "#####...";
constexpr const char* k_right = "...#####";
constexpr const char* k_white = "........";

void test_patterns() {
    assert(perception::line_narrow([] { static float n[8]; pattern(k_line, n); return n; }()));
    float n[8];
    pattern(k_full, n);
    assert(!perception::line_narrow(n));
    char t[9];
    perception::line_mask_text(perception::line_dark_mask(n), t);
    assert(std::strcmp(t, "########") == 0);
    pattern(k_left, n);
    perception::line_mask_text(perception::line_dark_mask(n), t);
    assert(std::strcmp(t, k_left) == 0);  // text is left to right whatever the channel order
}

void test_crossing() {
    const auto e = run({{k_line, 100}, {k_full, 20}, {k_line, 60}});
    assert(e.size() == 1u && e[0].kind == line_event_kind::junction);
    assert(e[0].left && e[0].right && e[0].straight);
    assert(std::fabs(e[0].start_d_m - 0.100f) < 0.002f);
}

void test_t_from_stem() {
    const auto e = run({{k_line, 100}, {k_full, 20}, {k_white, 60}});
    assert(e.size() == 1u && e[0].kind == line_event_kind::junction);
    assert(e[0].left && e[0].right && !e[0].straight);
}

void test_side_branches_and_corner() {
    auto e = run({{k_line, 80}, {k_left, 20}, {k_line, 60}});
    assert(e.size() == 1u && e[0].left && !e[0].right && e[0].straight);
    e = run({{k_line, 80}, {k_right, 20}, {k_line, 60}});
    assert(e.size() == 1u && !e[0].left && e[0].right && e[0].straight);
    e = run({{k_line, 80}, {k_right, 20}, {k_white, 60}});  // corner to the right
    assert(e.size() == 1u && !e[0].left && e[0].right && !e[0].straight);
}

// 9 Dec: a left corner with the line ~1.5 cm left of centre: only 3 channels dark at the corner (not "wide").
void test_offcentre_corner() {
    auto e = run({{"..##....", 100}, {"###.....", 20}, {k_white, 40}});
    assert(e.size() == 1u && e[0].kind == line_event_kind::junction);
    assert(e[0].left && !e[0].right && !e[0].straight);
    assert(std::fabs(e[0].start_d_m - 0.100f) < 0.002f);
    e = run({{".....##.", 100}, {".....###", 20}, {k_white, 40}});  // mirrored: right corner
    assert(e.size() == 1u && e[0].kind == line_event_kind::junction && e[0].right && !e[0].left);
    // Drift off the edge (2 channels at most): still a lost line, not a corner.
    e = run({{"..##....", 50}, {".##.....", 30}, {"##......", 30}, {k_white, 40}});
    assert(e.size() == 1u && e[0].kind == line_event_kind::end);
}

void test_end_area_noise() {
    auto e = run({{k_line, 100}, {k_white, 40}});
    assert(e.size() == 1u && e[0].kind == line_event_kind::end);
    assert(std::fabs(e[0].start_d_m - 0.100f) < 0.002f);
    e = run({{k_line, 100}, {k_full, 100}});  // a dark square
    assert(e.size() == 1u && e[0].kind == line_event_kind::area);
    // One wide read and a short white gap: nothing.
    e = run({{k_line, 50}, {k_full, 1}, {k_line, 50}, {k_white, 10}, {k_line, 50}}, true);
    assert(e.empty());
    // Two crossings in a row (straight on over the first).
    e = run({{k_line, 100}, {k_full, 20}, {k_line, 300}, {k_full, 20}, {k_line, 60}}, true);
    assert(e.size() == 2u && e[1].kind == line_event_kind::junction);
}

// Piece approach: the line runs into the square (all channels alike: mid grey, dark or white) -> square at the edge.
std::vector<line_event> run_square(const std::vector<leg>& legs, float level) {
    perception::line_events ev;
    ev.reset(0.0f);
    ev.expect_square(true);
    std::vector<line_event> out;
    float d = 0.0f;
    for (const leg& l : legs) {
        const float end = d + static_cast<float>(l.mm) * 0.001f;
        float norm[k_line_ch];
        pattern(l.p, norm);
        if (l.p[0] == 'q') for (float& v : norm) v = level;  // the square
        while (d < end) {
            const line_event e = ev.update(norm, d);
            if (e.kind != line_event_kind::none) {
                out.push_back(e);
                return out;
            }
            d += 0.00025f;  // 0.05 m/s
        }
    }
    return out;
}

void test_square() {
    for (float level : {0.45f, 0.9f, 0.02f}) {  // green-ish, blue-ish dark, reads white
        const auto e = run_square({{k_line, 100}, {"q", 50}}, level);
        assert(e.size() == 1u && e[0].kind == line_event_kind::square);
        assert(std::fabs(e[0].start_d_m - 0.100f) < 0.001f);
        assert(std::fabs(e[0].mean - level) < 0.01f);
    }
    // A plain line and a one-read glitch: nothing.
    const auto e = run_square({{k_line, 100}, {"q", 1}, {k_line, 100}}, 0.5f);
    assert(e.empty());
}

void test_follow_primitive() {
    control::primitives prim;
    control::primitive_config c{};
    c.track_width_m = 0.123f;
    c.max_linear_mps = 0.45f;
    c.max_angular_radps = 2.0f;
    c.linear_accel_mps2 = 0.5f;
    c.angular_accel_radps2 = 6.0f;
    c.default_timeout_us = 10000000ull;
    c.heading_kp_per_s = 8.0f;
    c.max_heading_corr_radps = 1.0f;
    c.settle_s = 0.15f;
    c.line_pp_gain = 1.0f;
    c.line_sensor_ahead_m = 0.073f;
    prim.set_config(c);
    core::pose p{};
    uint64_t t = 0u;
    prim.start_follow_line(p, 0.15f, 3.0f, t);
    // Simulate: unicycle, the line along y = 0.02 (robot starts 2 cm to its right) -> converges.
    float max_after = 0.0f;
    for (int i = 0; i < 600; ++i) {  // 3 s
        const float e = (0.02f - p.y_m) * std::cos(p.angle_rad) - 0.073f * std::sin(p.angle_rad);
        prim.set_line(e, true);
        const auto o = prim.step(p, 0.005f, t);
        const float v = 0.5f * (o.target.left_speed_mps + o.target.right_speed_mps);
        const float w = (o.target.right_speed_mps - o.target.left_speed_mps) / 0.123f;
        p.angle_rad += w * 0.005f;
        p.x_m += v * std::cos(p.angle_rad) * 0.005f;
        p.y_m += v * std::sin(p.angle_rad) * 0.005f;
        t += 5000u;
        if (i > 300) max_after = std::fmax(max_after, std::fabs(p.y_m - 0.02f));
    }
    std::printf("follow: y %.4f after 3 s (err after 1.5 s <= %.4f), x %.3f\n", p.y_m, max_after, p.x_m);
    assert(max_after < 0.002f);
    // Brake on request: stop 5 cm on, completed and still.
    const float d0 = prim.follow_travel_m();
    prim.stop_after(0.05f);
    int n = 0;
    while (prim.status() == control::primitive_status::running && n++ < 1000) {
        prim.set_line(0.0f, false);
        const auto o = prim.step(p, 0.005f, t);
        const float v = 0.5f * (o.target.left_speed_mps + o.target.right_speed_mps);
        p.x_m += v * std::cos(p.angle_rad) * 0.005f;
        p.y_m += v * std::sin(p.angle_rad) * 0.005f;
        t += 5000u;
    }
    std::printf("stop: %.4f m after the request (want 0.05)\n", prim.follow_travel_m() - d0);
    assert(prim.status() == control::primitive_status::completed);
    assert(std::fabs(prim.follow_travel_m() - d0 - 0.05f) < 0.004f);
}

}  // namespace

int main() {
    test_patterns();
    test_crossing();
    test_t_from_stem();
    test_side_branches_and_corner();
    test_offcentre_corner();
    test_end_area_noise();
    test_square();
    test_follow_primitive();
    std::printf("test_line_events: all passed\n");
    return 0;
}
