// Tiles (perception/tiles) on the robot's real calibration and test reads of 9 Dec (Robot-Dashboard telem_logs
// 20261209_085557): nearest signature, unknown when far from all of them.
#include <cassert>
#include <cstdio>

#include "tiles.h"
#include "tuning.h"

using namespace perabot;
using perception::tile_ref;

namespace {
core::colour_sample sample(uint16_t off, uint16_t r, uint16_t g, uint16_t b) {
    core::colour_sample s{};
    s.raw_off = off;
    s.raw_r = r;
    s.raw_g = g;
    s.raw_b = b;
    return s;
}

core::colour_class classify(const perception::colour_refs& refs, uint16_t off, uint16_t r, uint16_t g, uint16_t b) {
    const perception::tile_result t = perception::classify_tile(sample(off, r, g, b), refs);
    std::printf("  %4u/%4u/%4u/%4u -> %d  d %.3f %.3f %.3f %.3f  m %.3f\n", off, r, g, b, static_cast<int>(t.colour),
                static_cast<double>(t.dist[0]), static_cast<double>(t.dist[1]), static_cast<double>(t.dist[2]),
                static_cast<double>(t.dist[3]), static_cast<double>(t.margin));
    return t.colour;
}
}  // namespace

int main() {
    // The calibration: LED responses (lit - off) of floor, blue tile, green tile, red marker.
    constexpr float k_resp[perception::k_tile_refs][3] = {
        {3106.0f, 2789.0f, 2407.0f}, {2502.0f, 2678.0f, 2457.0f}, {2657.0f, 2731.0f, 1654.0f}, {3290.0f, 1910.0f, 1541.0f}};
    perception::colour_refs refs{};
    for (uint8_t k = 0u; k < perception::k_tile_refs; ++k) {
        for (uint8_t c = 0u; c < 3u; ++c) refs.resp[k][c] = k_resp[k][c];
    }
    // Nothing calibrated: unknown.
    assert(classify(refs, 236, 2717, 2906, 2675) == core::colour_class::colour_unknown);
    refs.have = perception::k_tile_refs_all;

    // Test-mode reads of each surface (also with another room light: the off reading).
    assert(classify(refs, 236, 2717, 2906, 2675) == core::colour_class::colour_blue);
    assert(classify(refs, 382, 2604, 2781, 2550) == core::colour_class::colour_blue);
    assert(classify(refs, 211, 2827, 2896, 1825) == core::colour_class::colour_green);
    assert(classify(refs, 350, 2761, 2855, 1769) == core::colour_class::colour_green);
    assert(classify(refs, 288, 3555, 2173, 1799) == core::colour_class::colour_red);
    assert(classify(refs, 513, 3601, 3302, 2928) == core::colour_class::colour_black);
    // The room light changed during the read (off 520 -> 1040): no surface; the maze reads again.
    assert(classify(refs, 1040, 3279, 2977, 2815) == core::colour_class::colour_unknown);
    // The surface the robot rested on (not calibrated): was "red" with the old 25 % radius; now unknown.
    assert(classify(refs, 143, 2799, 2036, 1384) == core::colour_class::colour_unknown);

    // Every pair at least colour_sep_low apart (the calibration's LOW warning).
    for (uint8_t a = 0u; a < perception::k_tile_refs; ++a) {
        for (uint8_t b = static_cast<uint8_t>(a + 1u); b < perception::k_tile_refs; ++b) {
            const float d = perception::tile_ref_separation(refs, static_cast<tile_ref>(a), static_cast<tile_ref>(b));
            std::printf("separation %u-%u %.3f\n", a, b, static_cast<double>(d));
            assert(d >= config::tuning::colour_sep_low);
        }
    }
    std::printf("test_tiles: ok\n");
    return 0;
}
