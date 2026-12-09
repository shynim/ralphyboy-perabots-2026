#include "tiles.h"

#include <cmath>

#include "tuning.h"

namespace perabot::perception {

namespace {
// Little scale freedom: most of every response is LED light reaching the LDR directly (~2500 counts on any surface,
// 9 Dec), which does not scale with the sensor's height; 0.7-1.4 made floor and blue tile only 9 % apart.
constexpr float k_scale_min = 0.95f;
constexpr float k_scale_max = 1.05f;
constexpr float k_unset = 9.0f;

float norm3(const float* v) noexcept { return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]); }

// The brightest calibrated signature: the unit of every distance (so the threshold does not depend on the light).
float unit_of(const colour_refs& refs) noexcept {
    float u = 0.0f;
    for (uint8_t k = 0u; k < k_tile_refs; ++k) {
        if ((refs.have >> k) & 1u) u = std::fmax(u, norm3(refs.resp[k]));
    }
    return std::fmax(u, 1.0f);
}

// |v - s * ref| with the best scale s in [k_scale_min, k_scale_max].
float scaled_dist(const float* v, const float* ref) noexcept {
    const float rr = ref[0] * ref[0] + ref[1] * ref[1] + ref[2] * ref[2];
    float s = (rr > 1e-6f) ? (v[0] * ref[0] + v[1] * ref[1] + v[2] * ref[2]) / rr : 1.0f;
    s = std::fmin(std::fmax(s, k_scale_min), k_scale_max);
    const float d[3] = {v[0] - s * ref[0], v[1] - s * ref[1], v[2] - s * ref[2]};
    return norm3(d);
}
}  // namespace

void colour_response(const core::colour_sample& s, float out[3]) noexcept {
    const float off = static_cast<float>(s.raw_off);
    out[0] = std::fmax(static_cast<float>(s.raw_r) - off, 0.0f);
    out[1] = std::fmax(static_cast<float>(s.raw_g) - off, 0.0f);
    out[2] = std::fmax(static_cast<float>(s.raw_b) - off, 0.0f);
}

tile_result classify_tile(const core::colour_sample& s, const colour_refs& refs) noexcept {
    tile_result t{};
    t.colour = core::colour_class::colour_unknown;
    t.best = tile_ref::floor;
    for (float& d : t.dist) d = k_unset;
    t.margin = 0.0f;
    if (refs.have == 0u) return t;
    float v[3];
    colour_response(s, v);
    const float unit = unit_of(refs);
    float best = k_unset;
    float second = k_unset;
    for (uint8_t k = 0u; k < k_tile_refs; ++k) {
        if (((refs.have >> k) & 1u) == 0u) continue;
        t.dist[k] = scaled_dist(v, refs.resp[k]) / unit;
        if (t.dist[k] < best) {
            second = best;
            best = t.dist[k];
            t.best = static_cast<tile_ref>(k);
        } else if (t.dist[k] < second) {
            second = t.dist[k];
        }
    }
    t.margin = second - best;
    if (best > config::tuning::colour_match_max_dist) return t;
    switch (t.best) {
        case tile_ref::blue: t.colour = core::colour_class::colour_blue; break;
        case tile_ref::green: t.colour = core::colour_class::colour_green; break;
        case tile_ref::red: t.colour = core::colour_class::colour_red; break;
        default: t.colour = core::colour_class::colour_black; break;
    }
    return t;
}

float tile_ref_separation(const colour_refs& refs, tile_ref a, tile_ref b) noexcept {
    const uint8_t ia = static_cast<uint8_t>(a);
    const uint8_t ib = static_cast<uint8_t>(b);
    if (((refs.have >> ia) & 1u) == 0u || ((refs.have >> ib) & 1u) == 0u) return k_unset;
    // Symmetric: the smaller of the two ways round (each with its own best scale).
    return std::fmin(scaled_dist(refs.resp[ia], refs.resp[ib]), scaled_dist(refs.resp[ib], refs.resp[ia])) /
           unit_of(refs);
}

}  // namespace perabot::perception
