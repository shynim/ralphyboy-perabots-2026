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
    assert(approx_eq(pi.step(0.0f, 0.0f, 0.0f, 0.005f), 0.0f));

    // Positive speed target with lagging measurement -> positive voltage (> ks + kv*v).
    const float v1 = pi.step(0.30f, 0.10f, 0.0f, 0.005f);
    assert(v1 > 2.30f && v1 <= 6.0f);

    // Direction reversal (forward -> reverse) triggers brief freeze (0 V).
    const float v_rev = pi.step(-0.30f, 0.25f, 0.0f, 0.005f);
    assert(approx_eq(v_rev, 0.0f));
    assert(pi.is_frozen());

    // Output is always bounded within [-max_volts, +max_volts].
    pi.reset();
    const float v_sat = pi.step(1.50f, 0.0f, 0.0f, 0.005f);
    assert(approx_eq(v_sat, 6.0f));

    // Position term = ki x (target distance - real wheel distance), not integrated measured speed.
    // Constant target 0.2 m/s, no accel after the first tick; the measured speed is lagged/wrong on purpose.
    wheel_pi_gains h = g;
    h.kp = 0.0f;
    h.ki = 1000.0f;
    h.ka_v_per_mps2 = 0.0f;
    h.max_integrator_volts = 3.0f;
    wheel_pi pp;
    pp.set_gains(h);
    float wheel_m = 5.0f;  // any origin
    (void)pp.step(0.20f, 0.0f, wheel_m, 0.005f);          // target 1 mm ahead of the wheel
    assert(approx_eq(pp.position_error_m(), 0.001f, 1e-6f));
    assert(approx_eq(pp.integrator_volts(), 1.0f, 1e-3f));
    wheel_m += 0.001f;                                     // wheel caught up exactly
    (void)pp.step(0.20f, 0.0f, wheel_m, 0.005f);          // target +1 mm again
    assert(approx_eq(pp.position_error_m(), 0.001f, 1e-6f));
    wheel_m += 0.003f;                                     // wheel 1 mm ahead of the new target
    (void)pp.step(0.20f, 0.20f, wheel_m, 0.005f);
    assert(approx_eq(pp.position_error_m(), -0.001f, 1e-6f));

    // Stalled wheel: the position term stops at max_integrator_volts and the target is dragged along,
    // so releasing it does not cause a lurch (error flips sign within a few mm of wheel travel).
    for (int i = 0; i < 400; ++i) {
        (void)pp.step(0.20f, 0.0f, wheel_m, 0.005f);       // 2 s, 0.4 m of target, wheel stuck
    }
    assert(approx_eq(pp.integrator_volts(), 3.0f, 1e-3f));
    assert(approx_eq(pp.position_error_m(), 0.003f, 1e-6f));
    wheel_m += 0.005f;                                     // wheel released, moves 5 mm in one tick
    (void)pp.step(0.20f, 0.20f, wheel_m, 0.005f);
    assert(pp.position_error_m() < 0.0f);

    // Feedforward only (ki 0): no position term at all.
    h.ki = 0.0f;
    pp.set_gains(h);
    pp.reset();
    (void)pp.step(0.20f, 0.0f, 0.0f, 0.005f);
    (void)pp.step(0.20f, 0.0f, 0.0f, 0.005f);
    assert(approx_eq(pp.integrator_volts(), 0.0f));

    std::printf("test_wheel_pi passed\n");
    return 0;
}
