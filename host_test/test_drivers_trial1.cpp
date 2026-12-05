#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "encoders.h"
#include "tuning.h"
#include "geometry.h"
#include "expander.h"
#include "imu.h"
#include "lidar.h"
#include "motors.h"
#include "sonar.h"

namespace {

class FakeRegBus final : public perabot::drivers::register_bus {
public:
    bool init(int, int, int, uint32_t, uint32_t) noexcept override { return true; }
    bool write_reg(uint8_t addr, uint8_t reg, const uint8_t* data, size_t len) noexcept override {
        (void)addr;
        if (fail_next_ || data == nullptr || reg + len > sizeof(regs_)) {
            return false;
        }
        std::memcpy(&regs_[reg], data, len);
        return true;
    }

    bool read_reg(uint8_t addr, uint8_t reg, uint8_t* data, size_t len) noexcept override {
        (void)addr;
        if (fail_next_ || data == nullptr || reg + len > sizeof(regs_)) {
            return false;
        }
        std::memcpy(data, &regs_[reg], len);
        return true;
    }

    bool recover_bus() noexcept override {
        recoveries_ += 1u;
        fail_next_ = false;
        return true;
    }

    uint8_t regs_[32]{};
    bool fail_next_{false};
    uint32_t recoveries_{0u};
};

class FakePwm final : public perabot::drivers::pwm_output {
public:
    bool init(int, int, uint32_t, uint8_t, bool) noexcept override { return true; }
    bool set_duty(float duty01) noexcept override {
        last_duty_ = duty01;
        return true;
    }
    void force_low_immediate() noexcept override {
        forced_low_ = true;
        last_duty_ = 0.0f;
    }
    float last_duty_{0.0f};
    bool forced_low_{false};
};

class FakePcnt final : public perabot::drivers::pulse_counter {
public:
    bool init(int, int, int, uint32_t) noexcept override { return true; }
    int64_t read_accumulated_count() noexcept override { return count_; }
    void reset() noexcept override { count_ = 0; }
    int64_t count_{0};
};

class FakeByteSource final : public perabot::drivers::byte_source {
public:
    void push_bytes(const uint8_t* src, size_t len, uint64_t time_us) noexcept {
        for (size_t i = 0u; i < len && count_ < sizeof(buf_) / sizeof(buf_[0]); ++i) {
            buf_[count_].byte = src[i];
            buf_[count_].time_us = time_us + i * 87ULL;
            count_ += 1u;
        }
    }

    size_t read(perabot::drivers::timestamped_byte* dst,
                size_t max_items,
                uint64_t now_us) noexcept override {
        (void)now_us;
        size_t n = 0u;
        while (n < max_items && read_idx_ < count_) {
            dst[n++] = buf_[read_idx_++];
        }
        return n;
    }

    bool init(int, int, int, int, size_t, bool) noexcept override { return true; }
    uint32_t overflow_count() const noexcept override { return 0u; }
    void flush() noexcept override {
        read_idx_ = 0u;
        count_ = 0u;
    }

    perabot::drivers::timestamped_byte buf_[512]{};
    size_t count_{0u};
    size_t read_idx_{0u};
};

class FakeEdgeTimer final : public perabot::drivers::edge_timer {
public:
    bool init_capture(int, int, bool) noexcept override { return true; }
    bool init_edge_irq(int, bool) noexcept override { return true; }
    void arm(uint64_t arm_time_us) noexcept override {
        armed_ = true;
        armed_us_ = arm_time_us;
    }
    void disarm() noexcept override { armed_ = false; }
    bool poll_fall_time(uint64_t&) noexcept override { return false; }
    bool poll_last_pulse(uint64_t& rise_us,
                         uint64_t& fall_us,
                         bool& is_high_now) noexcept override {
        rise_us = rise_us_;
        fall_us = fall_us_;
        is_high_now = high_now_;
        return has_pulse_;
    }

    bool armed_{false};
    uint64_t armed_us_{0ULL};
    bool has_pulse_{false};
    uint64_t rise_us_{0ULL};
    uint64_t fall_us_{0ULL};
    bool high_now_{false};
};

void test_expander_and_motor_handshake() {
    FakeRegBus bus;
    perabot::drivers::expander_driver exp;
    assert(exp.init(&bus, 0x20u));
    assert((exp.shadow_porta() & perabot::drivers::expander_driver::k_stby_mask) == 0u);

    FakePwm pwm_l;
    FakePwm pwm_r;
    perabot::core::mailbox<perabot::core::dir_request> req_box;
    perabot::core::mailbox<perabot::core::dir_applied> app_box;

    perabot::drivers::motor_driver motors;
    assert(motors.init(&pwm_l, &pwm_r, &req_box, &app_box));
    motors.set_rail_voltage(6.0f);

    perabot::core::wheel_target tgt{};
    tgt.left_speed_mps = 0.30f;
    tgt.right_speed_mps = 0.30f;

    auto out1 = motors.apply_wheel_targets(tgt, 3.0f, 3.0f, 0.005f, 10000ULL, false, false);
    assert(out1.dir_pending_left);
    assert(std::fabs(out1.left_duty01) < 1e-5f);

    perabot::core::dir_request req{};
    assert(req_box.read(req));
    perabot::core::dir_applied app{};
    assert(exp.apply_direction(req, app, 10500ULL));
    app_box.write(app);

    auto out2 = motors.apply_wheel_targets(tgt, 3.0f, 3.0f, 0.005f, 15000ULL, false, false);
    assert(!out2.dir_pending_left);
    assert(out2.left_duty01 > 0.03f);

    uint64_t t_us = 20000ULL;
    perabot::drivers::motor_step_output ramped = out2;
    for (int i = 0; i < 15; ++i) {
        ramped = motors.apply_wheel_targets(tgt, 3.0f, 3.0f, 0.005f, t_us, false, false);
        t_us += 5000ULL;
    }
    assert(ramped.left_duty01 > 0.4f);
}

// Step 4b: small opposite volts must not reverse a wheel (no I2C handshake, no dead tick); big ones and a
// target the other way must. Encoder speed uses a fixed window of the newest steps.
void test_motor_reverse_threshold_and_encoder_window() {
    FakeRegBus bus;
    perabot::drivers::expander_driver exp;
    assert(exp.init(&bus, 0x20u));
    FakePwm pwm_l;
    FakePwm pwm_r;
    perabot::core::mailbox<perabot::core::dir_request> req_box;
    perabot::core::mailbox<perabot::core::dir_applied> app_box;
    perabot::drivers::motor_driver motors;
    assert(motors.init(&pwm_l, &pwm_r, &req_box, &app_box));
    motors.set_rail_voltage(8.0f);
    motors.set_slew_limit(1000.0f);
    motors.set_reverse_threshold(0.8f);

    uint64_t t_us = 10000ULL;
    auto run = [&](float speed, float volts) {
        perabot::core::wheel_target tgt{};
        tgt.left_speed_mps = speed;
        tgt.right_speed_mps = speed;
        auto out = motors.apply_wheel_targets(tgt, volts, volts, 0.005f, t_us, false, false);
        perabot::core::dir_request req{};
        if (req_box.read(req)) {  // SENSOR_IO's part of the handshake, done at once
            perabot::core::dir_applied app{};
            assert(exp.apply_direction(req, app, t_us + 500ULL));
            app_box.write(app);
        }
        t_us += 5000ULL;
        return out;
    };

    (void)run(0.3f, 3.0f);                       // coast -> forward request
    auto out = run(0.3f, 3.0f);
    assert(motors.applied_left_dir() == perabot::core::dir_state::dir_fwd);
    assert(std::fabs(out.left_duty01 - 3.0f / 8.0f) < 1e-4f);

    out = run(0.3f, -0.5f);                      // small opposite push: stay forward, 0 V
    assert(!out.dir_pending_left);
    assert(out.left_duty01 < 1e-6f);
    assert(motors.applied_left_dir() == perabot::core::dir_state::dir_fwd);
    out = run(0.3f, 2.0f);                       // and back to driving with no handshake
    assert(!out.dir_pending_left);
    assert(std::fabs(out.left_duty01 - 2.0f / 8.0f) < 1e-4f);

    out = run(0.3f, -1.5f);                      // strong opposite push: reverse (active braking)
    assert(out.dir_pending_left);
    assert(out.left_duty01 < 1e-6f);
    out = run(0.3f, -1.5f);
    assert(motors.applied_left_dir() == perabot::core::dir_state::dir_rev);
    assert(std::fabs(out.left_duty01 - 1.5f / 8.0f) < 1e-4f);

    out = run(0.3f, -0.3f);                      // braking eases off: stays reversed, keeps braking softly
    assert(!out.dir_pending_left);
    assert(std::fabs(out.left_duty01 - 0.3f / 8.0f) < 1e-4f);
    out = run(0.3f, 0.5f);                       // push forward again (target is forward): forward again
    assert(out.dir_pending_left);
    (void)run(0.3f, 0.5f);
    assert(motors.applied_left_dir() == perabot::core::dir_state::dir_fwd);
    // So a reversal needs a swing from >= 0 V to below -0.8 V: noise around 0 V cannot chatter.

    out = run(-0.3f, 0.0f);                      // target the other way (wheel_pi frozen, 0 V): reverse
    assert(out.dir_pending_left);

    // Encoder speed window: steps of 10, 20, 30 counts per 5 ms.
    FakePcnt pcnt_l;
    FakePcnt pcnt_r;
    perabot::drivers::encoders_driver enc;
    assert(enc.init(&pcnt_l, &pcnt_r));
    assert(enc.speed_window() == perabot::config::tuning::encoder_speed_window_ticks);
    enc.set_geometry(0.045f, 0.122f, 1000.0f, 1000.0f);
    const float m_per_count = 3.14159265f * 0.045f / 1000.0f;
    const int64_t sl = perabot::config::geometry::encoder_sign_left;
    (void)enc.step(0ULL);
    pcnt_l.count_ = 10 * sl;
    (void)enc.step(5000ULL);
    pcnt_l.count_ = 30 * sl;
    (void)enc.step(10000ULL);
    pcnt_l.count_ = 60 * sl;
    enc.set_speed_window(1u);
    auto ws = enc.step(15000ULL);
    assert(std::fabs(ws.left_speed_mps - 30.0f * m_per_count / 0.005f) < 1e-3f);   // newest step only
    enc.set_speed_window(2u);
    pcnt_l.count_ = 100 * sl;                                                         // +40
    ws = enc.step(20000ULL);
    assert(std::fabs(ws.left_speed_mps - 70.0f * m_per_count / 0.010f) < 1e-3f);   // 30 + 40 over 10 ms
    enc.set_speed_window(9u);
    assert(enc.speed_window() == perabot::drivers::encoders_driver::k_speed_avg_window);
    enc.set_speed_window(0u);
    assert(enc.speed_window() == 1u);
}

void test_encoders_imu_lidar_sonar() {
    FakePcnt pcnt_l;
    FakePcnt pcnt_r;
    pcnt_l.count_ = 0;
    pcnt_r.count_ = 0;

    perabot::drivers::encoders_driver enc;
    assert(enc.init(&pcnt_l, &pcnt_r));
    enc.set_geometry(0.045f, 0.122f, 360.0f, 360.0f);
    (void)enc.step(1000000ULL);
    pcnt_l.count_ = 360 * perabot::config::geometry::encoder_sign_left;  // mirrored encoder
    pcnt_r.count_ = 360 * perabot::config::geometry::encoder_sign_right;
    const auto ws = enc.step(2000000ULL);
    const float expected_circ = 3.14159265358979323846f * 0.045f;
    assert(std::fabs(ws.left_speed_mps - expected_circ) < 1e-3f);

    // Config defaults (no set_geometry): one measured wheel turn in 1 s = one circumference per second.
    perabot::drivers::encoders_driver enc_cfg;
    pcnt_l.count_ = 0;
    pcnt_r.count_ = 0;
    assert(enc_cfg.init(&pcnt_l, &pcnt_r));
    (void)enc_cfg.step(1000000ULL);
    const int32_t turn = static_cast<int32_t>(perabot::config::geometry::encoder_cpr_left);
    pcnt_l.count_ = turn * perabot::config::geometry::encoder_sign_left;
    pcnt_r.count_ = turn * perabot::config::geometry::encoder_sign_right;
    const auto ws_cfg = enc_cfg.step(2000000ULL);
    // Each wheel at its own calibrated diameter (geometry.h, step 4c-1).
    const float circ_l = 3.14159265358979323846f * perabot::config::geometry::wheel_diameter_left_m;
    const float circ_r = 3.14159265358979323846f * perabot::config::geometry::wheel_diameter_right_m;
    assert(std::fabs(ws_cfg.left_speed_mps - circ_l) < 1e-3f);
    assert(std::fabs(ws_cfg.right_speed_mps - circ_r) < 1e-3f);
    assert(std::fabs(circ_l - circ_r) > 1e-3f);  // they really differ

    uint8_t rvc[19]{};
    rvc[0] = 0xAAu;
    rvc[1] = 0x55u;
    rvc[2] = 7u;
    rvc[3] = 0x94u;
    rvc[4] = 0x11u;
    uint8_t sum = 0u;
    for (size_t i = 2u; i < 18u; ++i) {
        sum = static_cast<uint8_t>(sum + rvc[i]);
    }
    rvc[18] = sum;

    FakeByteSource imu_uart;
    imu_uart.push_bytes(rvc, sizeof(rvc), 500000ULL);
    perabot::drivers::imu_driver imu;
    assert(imu.init(&imu_uart));
    imu.step(510000ULL);
    assert(imu.latest().status == perabot::core::sample_status::ok);
    assert(std::fabs(imu.latest().yaw_rad - (45.0f * 3.14159265358979323846f / 180.0f)) < 1e-3f);

    uint8_t pkt[22]{};
    pkt[0] = 0xFAu;
    pkt[1] = 0xA0u;
    pkt[2] = 0x00u;
    pkt[3] = 0x4Bu;
    pkt[4] = 0xF4u;
    pkt[5] = 0x01u;
    uint16_t s = 0u;
    for (size_t i = 0u; i < 20u; i += 2u) {
        const uint16_t w = static_cast<uint16_t>(pkt[i]) | (static_cast<uint16_t>(pkt[i + 1u]) << 8);
        s = static_cast<uint16_t>(s + w);
    }
    const uint16_t chk = static_cast<uint16_t>(0x7FFFu - (s & 0x7FFFu));
    pkt[20] = static_cast<uint8_t>(chk & 0xFFu);
    pkt[21] = static_cast<uint8_t>((chk >> 8) & 0xFFu);

    FakeByteSource lidar_uart;
    FakePwm lidar_pwm;
    lidar_uart.push_bytes(pkt, sizeof(pkt), 600000ULL);
    perabot::drivers::lidar_driver lidar;
    assert(lidar.init(&lidar_uart, &lidar_pwm));
    lidar.step(610000ULL);
    assert(std::fabs(lidar.current_rpm() - 300.0f) < 1e-2f);
    lidar.step(660000ULL);
    assert(lidar.latest().point_count == 4u);
    assert(std::fabs(lidar.latest().range_m[0] - 0.50f) < 1e-3f);

    FakeRegBus sonar_bus;
    perabot::drivers::expander_driver sonar_exp;
    assert(sonar_exp.init(&sonar_bus, 0x20u));
    FakeEdgeTimer t0, t1, t2, t3, t4;
    perabot::drivers::edge_timer* timers[5]{&t0, &t1, &t2, &t3, &t4};
    perabot::drivers::sonar_array_driver sonar;
    assert(sonar.init(&sonar_exp, timers));
    sonar.step(100000ULL);
    t0.has_pulse_ = true;
    t0.rise_us_ = 100020ULL;
    t0.fall_us_ = 101186ULL;
    sonar.step(105000ULL);
    assert(sonar.latest(0u).status == perabot::core::sample_status::ok);
    assert(std::fabs(sonar.latest(0u).range_m - 0.20f) < 0.01f);
}

}  // namespace

int main() {
    test_expander_and_motor_handshake();
    test_motor_reverse_threshold_and_encoder_window();
    std::printf("ok: motor reverse threshold, encoder speed window\n");
    test_encoders_imu_lidar_sonar();
    std::printf("PASS: test_drivers_trial1\n");
    return 0;
}
