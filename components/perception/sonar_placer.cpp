#include "sonar_placer.h"

#include <cmath>

#include "units.h"

namespace perabot::perception {

void sonar_placer::reset() noexcept {
    for (size_t i = 0u; i < k_sonars; ++i) n_[i] = 0u;
}

sonar_place sonar_placer::add(uint8_t id, float range_m, float sx_m, float sy_m, float axis_rad, uint64_t t_us) noexcept {
    sonar_place out{};
    if (id >= k_sonars) return out;
    ping* b = buf_[id];
    uint8_t& n = n_[id];
    const bool usable = std::isfinite(range_m) && range_m >= p_.min_range_m && range_m <= p_.max_range_m;
    if (!usable) {  // no echo / too far: the run ends (the reflector left the cone or the beam)
        n = 0u;
        return out;
    }
    out.echo = true;
    out.axis_x_m = sx_m + range_m * std::cos(axis_rad);
    out.axis_y_m = sy_m + range_m * std::sin(axis_rad);
    if (n > 0u && t_us - b[n - 1u].t > p_.max_gap_us) n = 0u;
    // Drop old echoes, then append (the oldest goes when full).
    uint8_t k0 = 0u;
    while (k0 < n && t_us - b[k0].t > p_.max_age_us) ++k0;
    if (n == k_keep && k0 == 0u) k0 = 1u;
    for (uint8_t i = k0; i < n; ++i) b[i - k0] = b[i];
    n = static_cast<uint8_t>(n - k0);
    b[n++] = ping{sx_m, sy_m, axis_rad, range_m, t_us};
    out.pings = n;
    if (n < p_.min_pings) return out;

    // Candidate directions b from the newest sensor; both models; rms over the run.
    constexpr int k_steps = 85;  // 1 deg steps across +-42 deg
    float rms_face[k_steps];
    float rms_point[k_steps];
    float best = 1e9f;
    int best_k = -1;
    bool best_face = true;
    const ping& q = b[n - 1u];
    for (int k = 0; k < k_steps; ++k) {
        const float off = -p_.hear_half_rad + 2.0f * p_.hear_half_rad * static_cast<float>(k) / (k_steps - 1);
        const float dir = q.ax + off;
        const float ux = std::cos(dir);
        const float uy = std::sin(dir);
        const float px = q.sx + q.r * ux;
        const float py = q.sy + q.r * uy;
        float ef = 0.0f;
        float ep = 0.0f;
        bool face_ok = true;
        bool point_ok = true;
        for (uint8_t i = 0u; i < n; ++i) {
            const ping& w = b[i];
            // Face: perpendicular distance from this sensor to the plane through P with normal u, and the plane must
            // be within the hearing cone of this sensor's axis.
            const float df = (px - w.sx) * ux + (py - w.sy) * uy - w.r;
            if (std::fabs(core::wrap_angle_rad(dir - w.ax)) > p_.hear_half_rad) face_ok = false;
            ef += df * df;
            // Point: distance to P, P inside this sensor's cone.
            const float vx = px - w.sx;
            const float vy = py - w.sy;
            const float dp = std::sqrt(vx * vx + vy * vy) - w.r;
            if (std::fabs(core::wrap_angle_rad(std::atan2(vy, vx) - w.ax)) > p_.hear_half_rad) point_ok = false;
            ep += dp * dp;
        }
        rms_face[k] = face_ok ? std::sqrt(ef / static_cast<float>(n)) : 1e9f;
        rms_point[k] = point_ok ? std::sqrt(ep / static_cast<float>(n)) : 1e9f;
        if (rms_face[k] < best) {
            best = rms_face[k];
            best_k = k;
            best_face = true;
        }
        if (rms_point[k] < best) {
            best = rms_point[k];
            best_k = k;
            best_face = false;
        }
    }
    out.rms_m = best;
    if (best_k < 0 || best > p_.max_rms_m) return out;
    // Every b that fits about as well (either model): the reflector's direction is only known to this set.
    const float accept = std::fmax(1.5f * best, best + p_.accept_extra_m);
    int lo = k_steps;
    int hi = -1;
    for (int k = 0; k < k_steps; ++k) {
        if (rms_face[k] <= accept || rms_point[k] <= accept) {
            if (k < lo) lo = k;
            if (k > hi) hi = k;
        }
    }
    const float step = 2.0f * p_.hear_half_rad / (k_steps - 1);
    out.spread_rad = static_cast<float>(hi - lo) * step;
    if (out.spread_rad > p_.max_spread_rad) return out;
    // Place at the middle of the fitting set (the best b alone can sit at an edge of a flat minimum).
    const float dir = q.ax - p_.hear_half_rad + 0.5f * static_cast<float>(lo + hi) * step;
    out.placed = true;
    out.face = best_face;
    out.x_m = q.sx + q.r * std::cos(dir);
    out.y_m = q.sy + q.r * std::sin(dir);
    return out;
}

}  // namespace perabot::perception
