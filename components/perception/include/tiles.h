#pragma once

#include <cstdint>

#include "types.h"

namespace perabot::perception {

// Tiles: what lies under the colour sensor: the bare floor, a blue or a green tile (dead ends, rulebook 3.2), or a
// red marker (the ends). The sensor is one LDR beside a WS2812: a read lights it off / red / green / blue and the LED's
// response (lit - off) per colour is the surface's signature; the off reading cancels the room light.
enum class tile_ref : uint8_t { floor = 0, blue, green, red };
inline constexpr uint8_t k_tile_refs = 4u;
inline constexpr uint8_t k_tile_refs_all = (1u << k_tile_refs) - 1u;  // `have` with every surface

// The calibrated signatures (venue light: calibrate there). Saved to NVS as one blob.
struct colour_refs {
    uint32_t magic;
    uint16_t version;
    uint32_t crc32;
    float resp[k_tile_refs][3];  // LED response r, g, b (ADC counts) per surface
    uint8_t have;                // bit per tile_ref calibrated
};
inline constexpr uint32_t k_colour_refs_magic = 0x32524C43u;  // "CLR2" (4 surfaces; a 3-surface blob is ignored)

struct tile_result {
    core::colour_class colour;  // colour_black = floor, colour_blue, colour_green, colour_red; unknown = far from all
    tile_ref best;
    float dist[k_tile_refs];    // to each signature, as a fraction of the brightest one (unset = 9)
    float margin;               // second best - best
};

// The LED response of a read: lit - off per colour, never below 0.
void colour_response(const core::colour_sample& s, float out[3]) noexcept;

// Nearest signature, allowing the whole response to be 0.95-1.05x the signature's (the sensor a little higher or
// lower than at the calibration). Unknown if the best is further than config::tuning::colour_match_max_dist, or nothing
// is calibrated.
tile_result classify_tile(const core::colour_sample& s, const colour_refs& refs) noexcept;

// How far apart two signatures are (same measure as tile_result::dist): small = they can be confused.
float tile_ref_separation(const colour_refs& refs, tile_ref a, tile_ref b) noexcept;

}  // namespace perabot::perception
