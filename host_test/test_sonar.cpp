// Host test: sonar slots with 0.30 m max range. Uses the real EspCaptureTimer host build (1 MHz test resolution,
// so capture ticks = microseconds) to check that only the pinged sensor's echo is ever used.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>

#include "capture.h"
#include "expander.h"
#include "sonar.h"
#include "timing.h"

namespace {

namespace core = perabot::core;
namespace timing = perabot::config::timing;

class FakeRegBus final : public perabot::drivers::register_bus {
public:
    bool init(int, int, int, uint32_t, uint32_t) noexcept override { return true; }
    bool write_reg(uint8_t, uint8_t reg, const uint8_t* data, size_t len) noexcept override {
        if (data == nullptr || reg + len > sizeof(regs_)) return false;
        std::memcpy(&regs_[reg], data, len);
        ++writes_;
        return true;
    }
    bool read_reg(uint8_t, uint8_t reg, uint8_t* data, size_t len) noexcept override {
        if (data == nullptr || reg + len > sizeof(regs_)) return false;
        std::memcpy(data, &regs_[reg], len);
        return true;
    }
    bool recover_bus() noexcept override { return true; }
    uint8_t regs_[32]{};
    uint32_t writes_{0u};
};

enum : uint8_t { F = 0u, FL = 1u, FR = 2u, L = 3u, R = 4u };

struct rig {
    FakeRegBus bus;
    perabot::drivers::expander_driver exp;
    perabot::hal::EspCaptureTimer cap[5];
    perabot::drivers::sonar_array_driver sonar;

    rig() {
        assert(exp.init(&bus, 0x20u));
        perabot::drivers::edge_timer* t[5]{};
        for (int i = 0; i < 5; ++i) {
            assert(cap[i].init_capture(i, 10 + i, true));
            cap[i].set_test_resolution_hz(1000000u);
            t[i] = &cap[i];
        }
        assert(sonar.init(&exp, t));
    }
    void rise(uint8_t id, uint64_t t_us) { cap[id].on_hw_edge(true, static_cast<uint32_t>(t_us), t_us); }
    void fall(uint8_t id, uint64_t t_us) { cap[id].on_hw_edge(false, static_cast<uint32_t>(t_us), t_us); }
    void pulse(uint8_t id, uint64_t rise_us, uint32_t width_us) {
        rise(id, rise_us);
        fall(id, rise_us + width_us);
    }
};

// Schedule F, L, R, F, FL, FR; one ping per 50 ms slot.
void test_ranges_window_and_isolation() {
    rig r;
    const uint64_t t0 = 1000000ULL;

    r.sonar.step(t0);  // F pinged
    r.pulse(F, t0 + 450u, 1166u);  // 0.20 m
    r.sonar.step(t0 + 7000u);
    core::sonar_sample f = r.sonar.latest(F);
    assert(f.status == core::sample_status::ok && !f.no_echo);
    assert(std::fabs(f.range_m - 0.20f) < 0.005f);
    assert(f.timestamp_us == t0 + 450u + 1166u / 2u);
    assert(r.sonar.debug_info(F).rise_delay_us == 450u);

    // Less than the minimum gap since F: no new ping, even though SENSOR_IO woke.
    r.sonar.step(t0 + 45000u);
    r.sonar.step(t0 + 48999u);
    assert(r.sonar.latest(L).seq == 0u);

    // L pinged at +50 ms. Echo pin stays high past the window: nothing within 0.60 m.
    const uint64_t tl = t0 + 50000u;
    r.sonar.step(tl);
    r.rise(L, tl + 500u);
    r.sonar.step(tl + 6000u);  // still inside the decide window: no verdict yet
    assert(r.sonar.latest(L).seq == 0u);
    r.sonar.step(tl + 7000u);
    core::sonar_sample l = r.sonar.latest(L);
    assert(l.seq == 1u && l.status == core::sample_status::no_echo && l.no_echo && l.range_m == 0.0f);
    assert(r.sonar.health(L).state == core::health_state::health_ok);  // nothing near is normal
    // The far echo ends later (1.18 m): already decided, ignored.
    r.fall(L, tl + 500u + 6900u);
    r.sonar.step(tl + 10000u);
    assert(r.sonar.latest(L).seq == 1u);

    // R pinged at +100 ms. Meanwhile FL (not pinged, its channel disarmed) sees a pulse: must be ignored.
    const uint64_t tr = t0 + 100000u;
    r.sonar.step(tr);
    assert(r.sonar.debug_info(F).ping_gap_us == 0u);
    r.pulse(FL, tr + 300u, 900u);
    r.pulse(R, tr + 400u, 1500u);  // 0.257 m
    r.sonar.step(tr + 7000u);
    assert(r.sonar.latest(R).status == core::sample_status::ok);
    assert(std::fabs(r.sonar.latest(R).range_m - 0.257f) < 0.005f);
    assert(r.sonar.debug_info(R).ping_gap_us == 50000u);
    assert(r.sonar.latest(FL).seq == 0u);

    // F again at +150 ms: echo just past 0.60 m (3550 us) is reported as no_echo, not a range.
    const uint64_t tf = t0 + 150000u;
    r.sonar.step(tf);
    r.pulse(F, tf + 450u, 3550u);
    r.sonar.step(tf + 7000u);
    f = r.sonar.latest(F);
    assert(f.seq == 2u && f.status == core::sample_status::no_echo && f.range_m == 0.0f);

    // FL at +200 ms: its earlier stray pulse is gone; only the echo after its own trigger counts.
    const uint64_t tfl = t0 + 200000u;
    r.sonar.step(tfl);
    r.sonar.step(tfl + 1000u);
    assert(r.sonar.latest(FL).seq == 0u);
    r.pulse(FL, tfl + 2000u, 583u);  // 0.10 m
    r.sonar.step(tfl + 7000u);
    assert(r.sonar.latest(FL).seq == 1u && r.sonar.latest(FL).status == core::sample_status::ok);
    assert(std::fabs(r.sonar.latest(FL).range_m - 0.10f) < 0.005f);

    // FR at +250 ms: a pulse still running from before the trigger (armed mid-pulse) is not this ping's echo.
    const uint64_t tfr = t0 + 250000u;
    r.sonar.step(tfr);
    r.fall(FR, tfr + 200u);  // fall with no rise since arm: ignored by the capture
    r.sonar.step(tfr + 7000u);
    assert(r.sonar.latest(FR).status == core::sample_status::error);  // module never answered this trigger
}

void test_no_response_and_busy() {
    rig r;
    uint64_t t = 2000000ULL;
    // No sensor answers: echo pins never rise -> error, health_failed after 3 in a row.
    for (int slot = 0; slot < 18; ++slot, t += 50000u) {
        r.sonar.step(t);
        r.sonar.step(t + 7000u);
    }
    for (uint8_t id : {FL, FR, L, R}) {
        assert(r.sonar.latest(id).status == core::sample_status::error);
        assert(r.sonar.health(id).state == core::health_state::health_failed);
    }
    // A good answer clears the streak.
    r.sonar.step(t);  // slot 18 = F
    r.sonar.step(t + 7000u);
    t += 50000u;
    r.sonar.step(t);  // L
    r.pulse(L, t + 500u, 1000u);
    r.sonar.step(t + 7000u);
    assert(r.sonar.health(L).state == core::health_state::health_ok);
    t += 50000u;

    // R's echo pin is still high from earlier (module busy): no trigger, reported stuck, slot stays quiet.
    r.rise(R, t - 1000u);
    const uint32_t writes_before = r.bus.writes_;
    r.sonar.step(t);  // R slot
    assert(r.bus.writes_ == writes_before);  // no trigger write
    assert(r.sonar.latest(R).status == core::sample_status::stuck && r.sonar.latest(R).stuck);
    r.fall(R, t + 3000u);
    r.sonar.step(t + 7000u);
    assert(r.sonar.latest(R).status == core::sample_status::stuck);  // nothing new was published
}

// Irregular SENSOR_IO wakes (CTRL notifications): the trigger-to-trigger gap never drops below the minimum.
void test_gap_with_jittery_wakes() {
    rig r;
    uint64_t t = 3000000ULL;
    uint32_t pings = 0u;
    uint32_t last_seq_sum = 0u;
    for (int i = 0; i < 4000; ++i) {
        t += 1000u + static_cast<uint64_t>((i * 7919) % 4200);  // 1.0 .. 5.2 ms steps
        r.sonar.step(t);
        uint32_t seq_sum = 0u;
        for (uint8_t id = 0u; id < 5u; ++id) seq_sum += r.sonar.latest(id).seq;
        if (seq_sum != last_seq_sum) {
            last_seq_sum = seq_sum;
            ++pings;
        }
        for (uint8_t id = 0u; id < 5u; ++id) {
            const uint32_t gap = r.sonar.debug_info(id).ping_gap_us;
            assert(gap == 0u || gap >= timing::sonar_ping_gap_min_us);
        }
    }
    assert(pings > 200u);  // ~12 s of wakes / 50 ms
}

}  // namespace

int main() {
    test_ranges_window_and_isolation();
    test_no_response_and_busy();
    test_gap_with_jittery_wakes();
    std::printf("PASS: test_sonar\n");
    return 0;
}
