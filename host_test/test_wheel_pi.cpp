#include <cassert>
#include <cmath>
#include <cstdio>

#include "wheel_pi.h"

namespace {

bool approx_eq(float a, float b, float eps = 1e-3f) {
    return std::fabs(a - b) <= eps;
}

}  // namespace

int main() {
    using perabot::control::wheel_pi;
    using perabot::control::wheel_pi_gains;

    wheel_pi pi;
    wheel_pi_gains g{};
    g.kp = 1.5f;
    g.ki = 4.0f;
    g.ks_v = 0.50f;
    g.kv_v_per_mps = 6.0f;
    g.ka_v_per_mps2 = 0.10f;
    g.max_volts = 6.0f;
    g.max_integrator_volts = 2.0f;
    g.reverse_freeze_s = 0.04f;
    pi.set_gains(g);

    // Zero target and zero measured speed -> 0 V.
    assert(approx_eq(pi.step(0.0f, 0.0f, 0.005f), 0.0f));

    // Positive speed target with lagging measurement -> positive voltage (> ks + kv*v).
    const float v1 = pi.step(0.30f, 0.10f, 0.005f);
    assert(v1 > 2.30f && v1 <= 6.0f);

    // Direction reversal (forward -> reverse) triggers brief freeze (0 V).
    const float v_rev = pi.step(-0.30f, 0.25f, 0.005f);
    assert(approx_eq(v_rev, 0.0f));
    assert(pi.is_frozen());

    // Output is always bounded within [-max_volts, +max_volts].
    pi.reset();
    const float v_sat = pi.step(1.50f, 0.0f, 0.005f);
    assert(approx_eq(v_sat, 6.0f));

    std::printf("test_wheel_pi passed\n");
    return 0;
}
