#include "start_exit.h"

#include <cmath>

namespace perabot::planning {

namespace {

constexpr float k_step_m = 0.005f;
constexpr float k_turn_step_rad = 5.0f * 0.017453293f;
constexpr float k_sweep_step_rad = 2.0f * 0.017453293f;
constexpr float k_turn_cost_m_per_rad = 0.05f;  // a turn costs time too: 90 deg ~ 8 cm of driving

// Footprint corners' smallest x and y relative to the centre at heading (c, s): the clearance is then
// min(x + dx, y + dy). Computed once per heading (the search runs on the ESP32 at the start).
void corner_offsets(float c, float s, float& dx, float& dy) {
    namespace g = config::geometry;
    const float fx[4] = {g::footprint_front_m, g::footprint_front_m, -g::footprint_rear_m, -g::footprint_rear_m};
    const float fy[4] = {g::footprint_half_width_m, -g::footprint_half_width_m, g::footprint_half_width_m,
                         -g::footprint_half_width_m};
    dx = 1e9f;
    dy = 1e9f;
    for (int k = 0; k < 4; ++k) {
        dx = std::fmin(dx, c * fx[k] - s * fy[k]);
        dy = std::fmin(dy, s * fx[k] + c * fy[k]);
    }
}

// Does a straight move of d from (x, y) at heading (c, s) keep the footprint >= need?
bool straight_clear(float x, float y, float c, float s, float d, float need) {
    float dx = 0.0f;
    float dy = 0.0f;
    corner_offsets(c, s, dx, dy);
    const int n = static_cast<int>(std::fabs(d) / k_step_m + 0.5f);
    for (int j = 0; j <= n; ++j) {
        const float t = (n > 0) ? d * static_cast<float>(j) / static_cast<float>(n) : 0.0f;
        if (std::fmin(x + t * c + dx, y + t * s + dy) < need) return false;
    }
    return true;
}

// Does a turn on the spot by `turn` keep the footprint >= need all the way?
bool turn_clear(float x, float y, float a, float turn, float need) {
    const int n = static_cast<int>(std::fabs(turn) / k_sweep_step_rad) + 1;
    for (int j = 0; j <= n; ++j) {
        if (start_footprint_clearance(x, y, a + turn * static_cast<float>(j) / static_cast<float>(n)) < need) {
            return false;
        }
    }
    return true;
}

}  // namespace

float start_footprint_clearance(float x_m, float y_m, float angle_rad) noexcept {
    float dx = 0.0f;
    float dy = 0.0f;
    corner_offsets(std::cos(angle_rad), std::sin(angle_rad), dx, dy);
    return std::fmin(x_m + dx, y_m + dy);
}

start_exit plan_start_exit(const core::pose& p, float clear_m, float margin_m, float max_m) noexcept {
    start_exit out{false, 0.0f, 0.0f, 0.0f, std::fmin(p.x_m, p.y_m)};
    // The footprint box is conservative, so at the start it may already be inside the margin: then the way must
    // never get closer than it is now.
    const float need = std::fmin(margin_m, start_footprint_clearance(p.x_m, p.y_m, p.angle_rad) - 0.002f);
    const int steps = static_cast<int>(max_m / k_step_m + 0.5f);
    const int turns = static_cast<int>(3.14159265f / k_turn_step_rad + 0.5f);
    float best = 1e9f;
    const float c0 = std::cos(p.angle_rad);
    const float s0 = std::sin(p.angle_rad);
    for (int i = -steps; i <= steps; ++i) {
        const float d1 = static_cast<float>(i) * k_step_m;
        if (std::fabs(d1) >= best) continue;
        const float x1 = p.x_m + d1 * c0;
        const float y1 = p.y_m + d1 * s0;
        if (!straight_clear(p.x_m, p.y_m, c0, s0, d1, need)) continue;
        if (std::fmin(x1, y1) >= clear_m) {  // a straight move is enough
            best = std::fabs(d1);
            out = start_exit{true, d1, 0.0f, 0.0f, std::fmin(x1, y1)};
            continue;
        }
        for (int k = -turns; k <= turns; ++k) {
            if (k == 0) continue;
            const float turn = static_cast<float>(k) * k_turn_step_rad;
            const float base = std::fabs(d1) + k_turn_cost_m_per_rad * std::fabs(turn);
            if (base >= best) continue;
            if (!turn_clear(x1, y1, p.angle_rad, turn, need)) continue;
            const float a2 = p.angle_rad + turn;
            const float c2 = std::cos(a2);
            const float s2 = std::sin(a2);
            for (int j = 1; j <= 2 * steps; ++j) {
                const int mag = (j + 1) / 2;
                const float d2 = static_cast<float>((j % 2 == 1) ? mag : -mag) * k_step_m;
                if (base + std::fabs(d2) >= best) break;
                const float x2 = x1 + d2 * c2;
                const float y2 = y1 + d2 * s2;
                if (std::fmin(x2, y2) < clear_m) continue;
                if (!straight_clear(x1, y1, c2, s2, d2, need)) continue;
                best = base + std::fabs(d2);
                out = start_exit{true, d1, turn, d2, std::fmin(x2, y2)};
                break;
            }
        }
    }
    return out;
}

}  // namespace perabot::planning
