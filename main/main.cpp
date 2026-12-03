// L1 motors + encoders bench (automatic sequence). WHEELS OFF THE GROUND.
// CTRL (core 1, 5 ms): encoders -> sequencer -> motor_driver -> PWM, posts dir_request.
// SENSOR_IO (core 0): sole expander owner: dir_request -> port B -> dir_applied, STBY.
// TELEM (core 0): prints step results and a status line every 500 ms.
// ABORT button (GPIO0) stops everything at any time.
//
// Sequence: each wheel forward/reverse alone (signs, L/R wiring), both at 6 V (measure
// the VM rail with a meter), reversal handshake timing, deadband sweep per wheel, brake
// time, then STBY low and hand-turn mode for counts per wheel turn.

#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "clock.h"
#include "encoders.h"
#include "expander.h"
#include "i2c.h"
#include "mailbox.h"
#include "motors.h"
#include "pcnt.h"
#include "pins.h"
#include "pwm.h"
#include "spsc_ring.h"
#include "timing.h"
#include "tuning.h"
#include "types.h"

namespace {

namespace pins = perabot::config::pins;
namespace timing = perabot::config::timing;
namespace tuning = perabot::config::tuning;
namespace core = perabot::core;
namespace hal = perabot::hal;
namespace drivers = perabot::drivers;

constexpr const char* k_tag = "l1_motors";
constexpr uint32_t k_ctrl_period_ms = 5u;
constexpr uint32_t k_glitch_filter_ns = 1000u;
constexpr uint64_t k_status_period_us = 500000ULL;
constexpr int32_t k_min_move_counts = 20;          // a wheel "moved" in a run step
constexpr int32_t k_deadband_move_counts = 5;       // a wheel "started" in a 200 ms window
constexpr uint64_t k_deadband_window_us = 200000ULL;
constexpr float k_deadband_start_duty = 0.02f;
constexpr float k_deadband_step_duty = 0.01f;
constexpr float k_deadband_max_duty = 0.60f;
constexpr uint64_t k_brake_drive_us = 2000000ULL;
constexpr uint32_t k_brake_still_ticks = 4u;        // 20 ms with no count change = stopped
constexpr uint64_t k_late_cycle_us = 6000ULL;

// ---------------------------------------------------------------- sequence table
enum class step_kind : uint8_t { idle, run, reversal, deadband, brake, hand_turn };

constexpr uint8_t k_left = 1u;
constexpr uint8_t k_right = 2u;
constexpr uint8_t k_both = k_left | k_right;

struct step_def {
    step_kind kind;
    uint8_t wheels;
    float volts;
    uint32_t duration_ms;
    const char* label;
};

constexpr step_def k_steps[] = {
    {step_kind::idle, 0u, 0.0f, 5000u, "STBY high, motors off. Wheels must be OFF the ground"},
    {step_kind::run, k_left, 3.0f, 2000u, "left forward 3 V"},
    {step_kind::idle, 0u, 0.0f, 1000u, "stop"},
    {step_kind::run, k_left, -3.0f, 2000u, "left reverse 3 V"},
    {step_kind::idle, 0u, 0.0f, 1000u, "stop"},
    {step_kind::run, k_right, 3.0f, 2000u, "right forward 3 V"},
    {step_kind::idle, 0u, 0.0f, 1000u, "stop"},
    {step_kind::run, k_right, -3.0f, 2000u, "right reverse 3 V"},
    {step_kind::idle, 0u, 0.0f, 1000u, "stop"},
    {step_kind::run, k_both, 6.0f, 4000u, "both forward 6 V: MEASURE THE VM RAIL WITH A METER NOW"},
    {step_kind::idle, 0u, 0.0f, 1500u, "stop"},
    {step_kind::reversal, k_both, 3.0f, 3000u, "both +3 V, then -3 V: reversal handshake timing"},
    {step_kind::idle, 0u, 0.0f, 1500u, "stop"},
    {step_kind::deadband, k_left, 0.0f, 30000u, "left deadband sweep (duty +0.01 every 200 ms)"},
    {step_kind::idle, 0u, 0.0f, 1000u, "stop"},
    {step_kind::deadband, k_right, 0.0f, 30000u, "right deadband sweep (duty +0.01 every 200 ms)"},
    {step_kind::idle, 0u, 0.0f, 1000u, "stop"},
    {step_kind::brake, k_both, 4.0f, 4000u, "both 4 V for 2 s, then safe(): brake time"},
    {step_kind::idle, 0u, 0.0f, 1000u, "stop"},
    {step_kind::run, k_both, 2.0f, 2000u, "both forward 2 V: PWM works again after safe()"},
    {step_kind::idle, 0u, 0.0f, 1000u, "stop"},
    {step_kind::hand_turn, 0u, 0.0f, 0u,
     "DONE. STBY low. Turn each wheel exactly 10 turns forward by hand; counts/turn = delta / 10"},
};
constexpr size_t k_step_count = sizeof(k_steps) / sizeof(k_steps[0]);

// ---------------------------------------------------------------- CTRL -> TELEM data
enum class event_code : uint8_t { step_start, run_result, reversal_result, deadband_result, brake_result, fault };

enum class fault_code : int32_t { abort_button = 1, dir_handshake = 2, init = 3 };

struct bench_event {
    uint64_t t_us;
    event_code code;
    uint8_t step;
    int32_t a;
    int32_t b;
    float x;
    float y;
    int32_t c;
};

struct bench_status {
    uint64_t t_us;
    uint8_t step;
    bool halted;
    int8_t dir_l;
    int8_t dir_r;
    bool pending_l;
    bool pending_r;
    int32_t count_l;
    int32_t count_r;
    int32_t hand_base_l;
    int32_t hand_base_r;
    float duty_l;
    float duty_r;
    uint8_t motor_state;
    uint32_t ctrl_max_exec_us;
    uint32_t ctrl_max_jitter_us;
    uint32_t ctrl_late;
};

// ---------------------------------------------------------------- static objects
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
void crit_enter(void* ctx) { portENTER_CRITICAL(static_cast<portMUX_TYPE*>(ctx)); }
void crit_exit(void* ctx) { portEXIT_CRITICAL(static_cast<portMUX_TYPE*>(ctx)); }

hal::EspSystemClock s_clock;
hal::EspI2cBus s_i2c;
hal::EspPwmOutput s_pwm_left;
hal::EspPwmOutput s_pwm_right;
hal::EspPcntCounter s_pcnt_left;
hal::EspPcntCounter s_pcnt_right;
drivers::expander_driver s_expander;
drivers::motor_driver s_motors;
drivers::encoders_driver s_encoders;

core::mailbox<core::dir_request> s_dir_req;
core::mailbox<core::dir_applied> s_dir_applied;
core::mailbox<bench_status> s_status;
core::spsc_ring<bench_event, 32> s_events;

std::atomic<bool> s_stby_want{false};
std::atomic<uint32_t> s_expander_errors{0u};
std::atomic<uint8_t> s_expander_state{0u};
std::atomic<uint32_t> s_events_dropped{0u};
TaskHandle_t s_sensor_io_handle = nullptr;

TickType_t ticks_at_least_one(uint32_t ms) {
    const TickType_t t = pdMS_TO_TICKS(ms);
    return (t > 0) ? t : 1;
}

void push_event(const bench_event& ev) {
    if (!s_events.push(ev)) {
        s_events_dropped.fetch_add(1u);
    }
}

// ---------------------------------------------------------------- sequencer (runs in CTRL)
class bench_sequencer {
public:
    void tick(uint64_t now_us, const core::wheel_sample& ws, float dt_s) {
        if (!halted_ && gpio_get_level(static_cast<gpio_num_t>(pins::abort_btn_gpio)) == 0) {
            halt(now_us, fault_code::abort_button);
        }
        if (halted_) {
            publish(now_us, ws);
            return;
        }

        const step_def& st = k_steps[step_];
        if (!started_) {
            begin_step(now_us, ws, st);
        }
        const uint64_t elapsed_us = now_us - start_us_;
        float volts_l = 0.0f;
        float volts_r = 0.0f;
        bool drive = true;

        switch (st.kind) {
            case step_kind::idle:
                if (elapsed_us >= ms_to_us(st.duration_ms)) next_step();
                break;

            case step_kind::run:
                volts_l = (st.wheels & k_left) ? st.volts : 0.0f;
                volts_r = (st.wheels & k_right) ? st.volts : 0.0f;
                if (!mid_taken_ && elapsed_us >= 1000000ULL) {
                    mid_taken_ = true;
                    mid_us_ = now_us;
                    mid_l_ = ws.left_count;
                    mid_r_ = ws.right_count;
                }
                if (elapsed_us >= ms_to_us(st.duration_ms)) {
                    const float span_s = static_cast<float>(now_us - mid_us_) * 1e-6f;
                    bench_event ev = make_event(now_us, event_code::run_result);
                    ev.a = ws.left_count - base_l_;
                    ev.b = ws.right_count - base_r_;
                    ev.x = (span_s > 0.0f) ? static_cast<float>(ws.left_count - mid_l_) / span_s : 0.0f;
                    ev.y = (span_s > 0.0f) ? static_cast<float>(ws.right_count - mid_r_) / span_s : 0.0f;
                    push_event(ev);
                    next_step();
                }
                break;

            case step_kind::reversal: {
                const uint64_t half_us = ms_to_us(st.duration_ms) / 2u;
                const float v = (elapsed_us < half_us) ? st.volts : -st.volts;
                volts_l = v;
                volts_r = v;
                if (elapsed_us >= half_us && !flip_seen_) {
                    flip_seen_ = true;
                    flip_ticks_ = 0;
                }
                if (elapsed_us >= ms_to_us(st.duration_ms)) {
                    bench_event ev = make_event(now_us, event_code::reversal_result);
                    ev.a = applied_tick_;
                    ev.b = duty_tick_;
                    ev.c = violations_;
                    push_event(ev);
                    next_step();
                }
                break;
            }

            case step_kind::deadband: {
                const bool left = (st.wheels & k_left) != 0u;
                const int32_t count = left ? ws.left_count : ws.right_count;
                if (now_us - window_us_ >= k_deadband_window_us) {
                    const int32_t moved = std::abs(count - window_count_);
                    if (moved >= k_deadband_move_counts) {
                        bench_event ev = make_event(now_us, event_code::deadband_result);
                        ev.a = 1;
                        ev.x = sweep_duty_;
                        ev.c = moved;
                        push_event(ev);
                        next_step();
                        break;
                    }
                    window_us_ = now_us;
                    window_count_ = count;
                    sweep_duty_ += k_deadband_step_duty;
                }
                if (sweep_duty_ > k_deadband_max_duty || elapsed_us >= ms_to_us(st.duration_ms)) {
                    bench_event ev = make_event(now_us, event_code::deadband_result);
                    ev.a = 0;
                    ev.x = sweep_duty_;
                    push_event(ev);
                    next_step();
                    break;
                }
                const float v = sweep_duty_ * tuning::motor_rail_volts;
                volts_l = left ? v : 0.0f;
                volts_r = left ? 0.0f : v;
                break;
            }

            case step_kind::brake:
                if (elapsed_us < k_brake_drive_us) {
                    volts_l = st.volts;
                    volts_r = st.volts;
                    break;
                }
                drive = false;
                if (!braked_) {
                    braked_ = true;
                    brake_us_ = now_us;
                    brake_l_ = ws.left_count;
                    brake_r_ = ws.right_count;
                    s_motors.safe();
                } else if (ws.left_count == prev_l_ && ws.right_count == prev_r_) {
                    still_ticks_ += 1u;
                } else {
                    still_ticks_ = 0u;
                }
                if (still_ticks_ >= k_brake_still_ticks || elapsed_us >= ms_to_us(st.duration_ms)) {
                    const uint64_t still_for_us = static_cast<uint64_t>(still_ticks_) * timing::ctrl_period_us;
                    bench_event ev = make_event(now_us, event_code::brake_result);
                    ev.a = ws.left_count - brake_l_;
                    ev.b = ws.right_count - brake_r_;
                    ev.x = static_cast<float>(now_us - brake_us_ - still_for_us) * 1e-3f;
                    ev.c = (still_ticks_ >= k_brake_still_ticks) ? 1 : 0;
                    push_event(ev);
                    next_step();
                }
                break;

            case step_kind::hand_turn:
                break;
        }

        if (drive) {
            core::wheel_target target{};
            target.issue_time_us = now_us;
            target.left_speed_mps = nominal_speed(volts_l);
            target.right_speed_mps = nominal_speed(volts_r);
            const drivers::motor_step_output out =
                s_motors.apply_wheel_targets(target, volts_l, volts_r, dt_s, now_us, false, false);
            if (out.dir_timeout_fault) {
                halt(now_us, fault_code::dir_handshake);
            } else {
                if (out.dir_pending_left || out.dir_pending_right) {
                    xTaskNotifyGive(s_sensor_io_handle);
                }
                track_reversal(st, out);
            }
            pending_l_ = out.dir_pending_left;
            pending_r_ = out.dir_pending_right;
        }

        prev_l_ = ws.left_count;
        prev_r_ = ws.right_count;
        publish(now_us, ws);
    }

    void record_timing(uint32_t exec_us, uint32_t jitter_us, bool late) {
        if (exec_us > max_exec_us_) max_exec_us_ = exec_us;
        if (jitter_us > max_jitter_us_) max_jitter_us_ = jitter_us;
        if (late) late_ += 1u;
    }

private:
    static uint64_t ms_to_us(uint32_t ms) { return static_cast<uint64_t>(ms) * 1000ULL; }

    // The motor driver zeroes duty when the speed target is ~0, so give it a token speed.
    static float nominal_speed(float volts) {
        if (volts > 0.0f) return 0.1f;
        if (volts < 0.0f) return -0.1f;
        return 0.0f;
    }

    bench_event make_event(uint64_t now_us, event_code code) const {
        bench_event ev{};
        ev.t_us = now_us;
        ev.code = code;
        ev.step = static_cast<uint8_t>(step_);
        return ev;
    }

    void begin_step(uint64_t now_us, const core::wheel_sample& ws, const step_def& st) {
        started_ = true;
        start_us_ = now_us;
        base_l_ = ws.left_count;
        base_r_ = ws.right_count;
        mid_taken_ = false;
        mid_us_ = now_us;
        mid_l_ = ws.left_count;
        mid_r_ = ws.right_count;
        flip_seen_ = false;
        flip_ticks_ = 0;
        applied_tick_ = -1;
        duty_tick_ = -1;
        violations_ = 0;
        sweep_duty_ = k_deadband_start_duty;
        window_us_ = now_us;
        window_count_ = (st.wheels & k_left) ? ws.left_count : ws.right_count;
        braked_ = false;
        still_ticks_ = 0u;
        if (st.kind == step_kind::hand_turn) {
            s_stby_want.store(false);
            hand_base_l_ = ws.left_count;
            hand_base_r_ = ws.right_count;
        } else {
            s_stby_want.store(true);
        }
        push_event(make_event(now_us, event_code::step_start));
    }

    void next_step() {
        if (step_ + 1u < k_step_count) {
            step_ += 1u;
        }
        started_ = false;
    }

    // After the command flips sign: ticks until the expander confirms, ticks until duty
    // returns, and any tick where duty was non-zero while a direction was still pending.
    void track_reversal(const step_def& st, const drivers::motor_step_output& out) {
        if (st.kind != step_kind::reversal || !flip_seen_) return;
        flip_ticks_ += 1;
        if ((out.dir_pending_left && out.left_duty01 > 0.0f) ||
            (out.dir_pending_right && out.right_duty01 > 0.0f)) {
            violations_ += 1;
        }
        if (applied_tick_ < 0 && !out.dir_pending_left && !out.dir_pending_right &&
            s_motors.applied_left_dir() == core::dir_state::dir_rev &&
            s_motors.applied_right_dir() == core::dir_state::dir_rev) {
            applied_tick_ = flip_ticks_;
        }
        if (applied_tick_ >= 0 && duty_tick_ < 0 && out.left_duty01 > 0.0f && out.right_duty01 > 0.0f) {
            duty_tick_ = flip_ticks_;
        }
    }

    void halt(uint64_t now_us, fault_code why) {
        halted_ = true;
        s_motors.safe();
        s_stby_want.store(false);
        bench_event ev = make_event(now_us, event_code::fault);
        ev.a = static_cast<int32_t>(why);
        push_event(ev);
    }

    void publish(uint64_t now_us, const core::wheel_sample& ws) {
        bench_status st{};
        st.t_us = now_us;
        st.step = static_cast<uint8_t>(step_);
        st.halted = halted_;
        st.dir_l = static_cast<int8_t>(s_motors.applied_left_dir());
        st.dir_r = static_cast<int8_t>(s_motors.applied_right_dir());
        st.pending_l = pending_l_;
        st.pending_r = pending_r_;
        st.count_l = ws.left_count;
        st.count_r = ws.right_count;
        st.hand_base_l = hand_base_l_;
        st.hand_base_r = hand_base_r_;
        st.duty_l = s_motors.last_left_duty();
        st.duty_r = s_motors.last_right_duty();
        st.motor_state = static_cast<uint8_t>(s_motors.health().state);
        st.ctrl_max_exec_us = max_exec_us_;
        st.ctrl_max_jitter_us = max_jitter_us_;
        st.ctrl_late = late_;
        s_status.write(st);
    }

    size_t step_{0u};
    bool started_{false};
    bool halted_{false};
    uint64_t start_us_{0ULL};
    int32_t base_l_{0};
    int32_t base_r_{0};
    bool mid_taken_{false};
    uint64_t mid_us_{0ULL};
    int32_t mid_l_{0};
    int32_t mid_r_{0};
    bool flip_seen_{false};
    int32_t flip_ticks_{0};
    int32_t applied_tick_{-1};
    int32_t duty_tick_{-1};
    int32_t violations_{0};
    float sweep_duty_{k_deadband_start_duty};
    uint64_t window_us_{0ULL};
    int32_t window_count_{0};
    bool braked_{false};
    uint64_t brake_us_{0ULL};
    int32_t brake_l_{0};
    int32_t brake_r_{0};
    uint32_t still_ticks_{0u};
    int32_t prev_l_{0};
    int32_t prev_r_{0};
    int32_t hand_base_l_{0};
    int32_t hand_base_r_{0};
    bool pending_l_{false};
    bool pending_r_{false};
    uint32_t max_exec_us_{0u};
    uint32_t max_jitter_us_{0u};
    uint32_t late_{0u};
};

bench_sequencer s_seq;

// ---------------------------------------------------------------- tasks
void ctrl_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_ctrl_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;
        const float dt_s = static_cast<float>(period_us) * 1e-6f;

        const core::wheel_sample ws = s_encoders.step(now_us);
        s_seq.tick(now_us, ws, dt_s);

        const uint64_t exec_us = s_clock.now_us() - now_us;
        const uint64_t jitter_us = (period_us > timing::ctrl_period_us) ? period_us - timing::ctrl_period_us
                                                                        : timing::ctrl_period_us - period_us;
        s_seq.record_timing(static_cast<uint32_t>(exec_us), static_cast<uint32_t>(jitter_us),
                            period_us > k_late_cycle_us);
    }
}

void sensor_io_task(void*) {
    uint32_t last_req_id = 0u;
    bool stby_applied = false;
    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, ticks_at_least_one(k_ctrl_period_ms));
        const uint64_t now_us = s_clock.now_us();

        core::dir_request req{};
        if (s_dir_req.read(req) && req.req_id != last_req_id) {
            core::dir_applied applied{};
            (void)s_expander.apply_direction(req, applied, now_us);
            s_dir_applied.write(applied);
            last_req_id = req.req_id;
        }

        const bool want = s_stby_want.load();
        if (want != stby_applied && s_expander.set_stby(want)) {
            stby_applied = want;
        }

        s_expander.step(now_us);
        const core::health_report rep = s_expander.health();
        s_expander_errors.store(rep.error_count);
        s_expander_state.store(static_cast<uint8_t>(rep.state));
    }
}

const char* health_name(uint8_t s) {
    return (s == 0u) ? "OK" : (s == 1u) ? "DEGRADED" : "FAILED";
}

void print_event(const bench_event& ev) {
    const step_def& st = k_steps[ev.step];
    switch (ev.code) {
        case event_code::step_start:
            std::printf("\n[step %u/%u] %s\n", static_cast<unsigned>(ev.step) + 1u,
                        static_cast<unsigned>(k_step_count), st.label);
            break;

        case event_code::run_result: {
            std::printf("  counts dL=%" PRId32 " dR=%" PRId32 " | steady L=%.0f R=%.0f counts/s\n",
                        ev.a, ev.b, ev.x, ev.y);
            const int sign = (st.volts > 0.0f) ? 1 : -1;
            bool pass = true;
            for (int w = 0; w < 2; ++w) {
                const uint8_t mask = (w == 0) ? k_left : k_right;
                const char* name = (w == 0) ? "left" : "right";
                const int32_t d = (w == 0) ? ev.a : ev.b;
                const int32_t other = (w == 0) ? ev.b : ev.a;
                if ((st.wheels & mask) != 0u) {
                    if (std::abs(d) < k_min_move_counts) {
                        std::printf("  FAIL: %s encoder saw no motion (motor, STBY, wiring or encoder)\n", name);
                        pass = false;
                    } else if ((d > 0 ? 1 : -1) != sign) {
                        std::printf("  FAIL: %s counted the wrong way (motor or encoder sign is flipped)\n", name);
                        pass = false;
                    }
                } else if (std::abs(other) >= k_min_move_counts && std::abs(d) >= k_min_move_counts) {
                    std::printf("  FAIL: %s moved too (left/right swapped?)\n", name);
                    pass = false;
                }
            }
            std::printf("  -> %s (check by eye: wheel spun in the robot's %s direction)\n",
                        pass ? "PASS" : "FAIL", (sign > 0) ? "FORWARD" : "BACKWARD");
            break;
        }

        case event_code::reversal_result: {
            const bool pass = ev.a >= 0 && ev.a <= 2 && ev.c == 0;
            std::printf("  direction confirmed after %" PRId32 " ticks, duty back after %" PRId32
                        " ticks, duty-while-pending=%" PRId32 " -> %s (need <=2 ticks, 0 violations)\n",
                        ev.a, ev.b, ev.c, pass ? "PASS" : "FAIL");
            break;
        }

        case event_code::deadband_result:
            if (ev.a != 0) {
                std::printf("  started at duty %.2f (= %.2f V), %" PRId32 " counts in 200 ms\n",
                            ev.x, ev.x * tuning::motor_rail_volts, ev.c);
            } else {
                std::printf("  FAIL: no motion up to duty %.2f\n", ev.x);
            }
            break;

        case event_code::brake_result:
            std::printf("  stopped %s after %.0f ms; counts after brake L=%" PRId32 " R=%" PRId32 "\n",
                        (ev.c != 0) ? "" : "(NOT confirmed)", ev.x, ev.a, ev.b);
            break;

        case event_code::fault:
            std::printf("\n*** HALTED: %s. Motors safe, STBY low. Reset to run again. ***\n",
                        (ev.a == static_cast<int32_t>(fault_code::abort_button)) ? "ABORT button"
                        : (ev.a == static_cast<int32_t>(fault_code::dir_handshake))
                            ? "direction not confirmed in 20 ms (expander/I2C)"
                            : "init failed");
            break;
    }
}

void telem_task(void*) {
    uint64_t last_print_us = 0ULL;
    int32_t last_l = 0;
    int32_t last_r = 0;
    for (;;) {
        bench_event ev{};
        while (s_events.pop(ev)) {
            print_event(ev);
        }

        bench_status st{};
        const uint64_t now_us = s_clock.now_us();
        if (now_us - last_print_us >= k_status_period_us && s_status.read(st)) {
            const float span_s = (last_print_us > 0ULL) ? static_cast<float>(now_us - last_print_us) * 1e-6f : 0.0f;
            const float cps_l = (span_s > 0.0f) ? static_cast<float>(st.count_l - last_l) / span_s : 0.0f;
            const float cps_r = (span_s > 0.0f) ? static_cast<float>(st.count_r - last_r) / span_s : 0.0f;
            last_print_us = now_us;
            last_l = st.count_l;
            last_r = st.count_r;

            if (k_steps[st.step].kind == step_kind::hand_turn || st.halted) {
                std::printf("hand: L=%" PRId32 " (since start %+" PRId32 ")  R=%" PRId32 " (since start %+" PRId32
                            ") | ctrl max exec=%" PRIu32 " us jitter=%" PRIu32 " us late=%" PRIu32 "\n",
                            st.count_l, st.count_l - st.hand_base_l, st.count_r, st.count_r - st.hand_base_r,
                            st.ctrl_max_exec_us, st.ctrl_max_jitter_us, st.ctrl_late);
            } else {
                std::printf("  L cnt=%" PRId32 " %+6.0f c/s duty=%.2f dir=%+d%s | R cnt=%" PRId32
                            " %+6.0f c/s duty=%.2f dir=%+d%s | motors=%s exp=%s err=%" PRIu32 "\n",
                            st.count_l, cps_l, st.duty_l, st.dir_l, st.pending_l ? "*" : "",
                            st.count_r, cps_r, st.duty_r, st.dir_r, st.pending_r ? "*" : "",
                            health_name(st.motor_state), health_name(s_expander_state.load()),
                            s_expander_errors.load());
            }
        }
        if (s_events_dropped.load() > 0u) {
            std::printf("(%" PRIu32 " events dropped)\n", s_events_dropped.exchange(0u));
        }
        std::fflush(stdout);
        vTaskDelay(ticks_at_least_one(20u));
    }
}

bool init_hardware() {
    gpio_config_t abort_cfg{};
    abort_cfg.pin_bit_mask = 1ULL << pins::abort_btn_gpio;
    abort_cfg.mode = GPIO_MODE_INPUT;
    abort_cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    abort_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    abort_cfg.intr_type = GPIO_INTR_DISABLE;
    const bool abort_ok = gpio_config(&abort_cfg) == ESP_OK;

    // Expander first, so STBY is written low before the PWM pins come alive.
    const bool i2c_ok = s_i2c.init(pins::i2c0_port, pins::i2c0_sda_gpio, pins::i2c0_scl_gpio,
                                   pins::i2c0_freq_hz, timing::i2c_timeout_ms);
    const bool exp_ok = i2c_ok && s_expander.init(&s_i2c, pins::mcp23017_addr);

    const bool pwm_ok =
        s_pwm_left.init(pins::ledc_ch_motor_left, pins::motor_pwm_left_gpio, pins::motor_pwm_freq_hz,
                        pins::pwm_resolution_bits, false) &&
        s_pwm_right.init(pins::ledc_ch_motor_right, pins::motor_pwm_right_gpio, pins::motor_pwm_freq_hz,
                         pins::pwm_resolution_bits, false);
    const bool pcnt_ok =
        s_pcnt_left.init(pins::pcnt_unit_left, pins::enc_left_a_gpio, pins::enc_left_b_gpio, k_glitch_filter_ns) &&
        s_pcnt_right.init(pins::pcnt_unit_right, pins::enc_right_a_gpio, pins::enc_right_b_gpio, k_glitch_filter_ns);

    const bool motors_ok = pwm_ok && s_motors.init(&s_pwm_left, &s_pwm_right, &s_dir_req, &s_dir_applied);
    const bool enc_ok = pcnt_ok && s_encoders.init(&s_pcnt_left, &s_pcnt_right, nullptr);
    if (motors_ok) {
        s_motors.set_rail_voltage(tuning::motor_rail_volts);
        s_motors.set_slew_limit(tuning::motor_slew_volts_per_s / tuning::motor_rail_volts);
    }

    ESP_LOGI(k_tag, "init: abort=%d i2c=%d expander=%d pwm=%d pcnt=%d motors=%d encoders=%d",
             abort_ok, i2c_ok, exp_ok, pwm_ok, pcnt_ok, motors_ok, enc_ok);
    return abort_ok && exp_ok && motors_ok && enc_ok;
}

}  // namespace

extern "C" void app_main(void) {
    s_dir_req.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_dir_applied.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_status.set_critical_hooks(crit_enter, crit_exit, &s_mux);

    vTaskDelay(pdMS_TO_TICKS(300));
    if (!init_hardware()) {
        s_motors.safe();
        s_expander.safe();
        ESP_LOGE(k_tag, "init failed: nothing will move. Check wiring and the line above.");
        return;
    }
    ESP_LOGI(k_tag, "motors + encoders bench: sequence starts in 5 s. WHEELS OFF THE GROUND. "
                    "ABORT (GPIO0) stops everything.");

    // SENSOR_IO is created first so its handle exists before CTRL can notify it.
    (void)xTaskCreatePinnedToCore(sensor_io_task, "SENSOR_IO", timing::stack_bytes_sensor_io, nullptr,
                                  timing::prio_sensor_io, &s_sensor_io_handle, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(telem_task, "TELEM", timing::stack_bytes_telem, nullptr,
                                  timing::prio_telem, nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(ctrl_task, "CTRL", timing::stack_bytes_ctrl, nullptr,
                                  timing::prio_ctrl, nullptr, timing::core_ctrl);
}
