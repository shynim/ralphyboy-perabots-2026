// L2 step 4b: closed-loop wheel speed bench: wheel_pi (feedforward + PI) on each wheel following a trapezoid profile.
// Feedforward and gains come from the motor ID bench (tuning.h, 5 Dec). ROBOT ON THE FLOOR, ~0.6 m clear front and back.
// Touch task button 2 (B7) to start (again after "done" to repeat). ABORT (GPIO0) stops everything.
//
// Sequence: 5 controller configs (k_configs: H1 F1 F2 L1 F1f), each one move forward then the same move back.
// Step 4b-2: wheel_pi position term from encoder counts, fixed encoder speed window, reverse only past 0.8 V. A move = profile (both wheels same target speed) -> 0.5 s settle (target 0, coast) -> 0.8 s rest.
//
// CTRL (core 1, 5 ms): encoders -> profile -> wheel_pi x2 -> motor_driver -> PWM; one wheel_loop record per tick
//   for tools/wheel_loop_plot.py, and a one-line summary per move (speed rms error, end and settle position error).
// SENSOR_IO (core 0): sole I2C owner: dir_request -> port B -> dir_applied, STBY, touch button 2 on B7 (start).
// TELEM (core 0): WiFi frames to tools/telem_rx.py (debug build) + summaries and text on the UART.

#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "clock.h"
#include "encoders.h"
#include "expander.h"
#include "geometry.h"
#include "i2c.h"
#include "mailbox.h"
#include "motors.h"
#include "pcnt.h"
#include "pins.h"
#include "pwm.h"
#include "telem.h"
#include "timing.h"
#include "tuning.h"
#include "types.h"
#include "udp_link.h"
#include "units.h"
#include "wheel_pi.h"

namespace {

namespace pins = perabot::config::pins;
namespace geometry = perabot::config::geometry;
namespace timing = perabot::config::timing;
namespace tuning = perabot::config::tuning;
namespace core = perabot::core;
namespace hal = perabot::hal;
namespace drivers = perabot::drivers;

constexpr const char* k_tag = "l2_wheel_loop";
constexpr uint32_t k_ctrl_period_ms = 5u;
constexpr uint32_t k_io_wait_ms = 5u;              // SENSOR_IO also wakes on its own every 5 ms
constexpr uint64_t k_ctrl_late_us = 6000ull;
constexpr uint64_t k_io_late_us = 10000ull;
constexpr uint32_t k_glitch_filter_ns = 1000u;
constexpr uint8_t k_mcp_gpiob_reg = 0x13u;         // MCP23017 GPIOB: touch buttons B6/B7 (pins::mcp_btn_*)

#if defined(CONFIG_PERABOT_TELEM_WIFI)
constexpr const char* k_ssid = CONFIG_PERABOT_TELEM_WIFI_SSID;
constexpr const char* k_password = CONFIG_PERABOT_TELEM_WIFI_PASSWORD;
#else
constexpr const char* k_ssid = "";
constexpr const char* k_password = "";
#endif

// ---------------------------------------------------------------- test sequence
// Each config drives one move forward, then the same move back, so the robot ends near where it started.
// Trapezoid profile: accelerate at accel_mps2 to speed_mps, cruise, brake at accel_mps2, stop at dist_m.
struct bench_config {
    const char* name;      // short: fits the 48-byte summary line
    float kp_scale;        // x tuning::wheel_pi_kp (speed error)
    float ki_scale;        // x tuning::wheel_pi_ki (position error)
    uint32_t speed_window; // encoders_driver speed window, ticks
    float speed_mps;
    float accel_mps2;
    float dist_m;
};
// Step 4b-2 (plan B): position term from encoder counts, fixed speed window, reverse only past 0.8 V.
// Scales are of tuning.h (kp 14.5, ki 2268 since 4b-2), so this reproduces the 5 Dec run (log 20261205_090731).
// PASSED: L1 chosen (end error <= 0.3 mm, 0.27 V jitter, no reversals); F2 oscillated (2-tick speed lag).
constexpr bench_config k_configs[] = {
    {"H1", 2.0f, 0.5f, 1u, 0.30f, 1.0f, 0.40f},    // kp 29, ki 1134 (passed on 4b-1)
    {"F1", 4.0f, 1.0f, 1u, 0.30f, 1.0f, 0.40f},    // kp 58, ki 2268: Harrison's formula, 1-tick speed
    {"F2", 4.0f, 1.0f, 2u, 0.30f, 1.0f, 0.40f},    // kp 58, 2-tick speed
    {"L1", 1.0f, 1.0f, 1u, 0.30f, 1.0f, 0.40f},    // kp 14.5, ki 2268: the tuning.h defaults
    {"F1f", 4.0f, 1.0f, 1u, 0.40f, 1.5f, 0.50f},   // kp 58, faster move
};
constexpr uint32_t k_config_count = sizeof(k_configs) / sizeof(k_configs[0]);
constexpr uint32_t k_move_count = 2u * k_config_count;
constexpr uint64_t k_settle_us = 500000ull;   // target 0 (coast) after the profile: how far does it roll?
constexpr uint64_t k_rest_us = 800000ull;     // still, before the next move
constexpr uint64_t k_first_rest_us = 1000000ull;
constexpr float k_no_slew_duty_per_s = 1000.0f;  // wheel_pi owns the voltage; no extra filter in the driver

enum class bench_phase : uint8_t { waiting = 0, move = 1, settle = 2, rest = 3, done = 4, halted = 5 };

struct profile_point {
    float speed_mps;   // >= 0
    float pos_m;       // >= 0
    bool finished;
};

// Trapezoid (or triangle if dist is too short to reach speed) at time t since the move started.
profile_point profile_at(const bench_config& c, float t_s) {
    float v_peak = c.speed_mps;
    float t_acc = v_peak / c.accel_mps2;
    float d_acc = 0.5f * c.accel_mps2 * t_acc * t_acc;
    if (2.0f * d_acc > c.dist_m) {
        v_peak = std::sqrt(c.accel_mps2 * c.dist_m);
        t_acc = v_peak / c.accel_mps2;
        d_acc = 0.5f * c.dist_m;
    }
    const float t_cruise = (c.dist_m - 2.0f * d_acc) / v_peak;
    const float t_end = 2.0f * t_acc + t_cruise;
    if (t_s <= 0.0f) return {0.0f, 0.0f, false};
    if (t_s < t_acc) return {c.accel_mps2 * t_s, 0.5f * c.accel_mps2 * t_s * t_s, false};
    if (t_s < t_acc + t_cruise) return {v_peak, d_acc + v_peak * (t_s - t_acc), false};
    if (t_s < t_end) {
        const float tr = t_end - t_s;
        return {c.accel_mps2 * tr, c.dist_m - 0.5f * c.accel_mps2 * tr * tr, false};
    }
    return {0.0f, c.dist_m, true};
}

perabot::control::wheel_pi_gains gains_for(const bench_config& c) {
    perabot::control::wheel_pi_gains g{};
    g.kp = tuning::wheel_pi_kp * c.kp_scale;
    g.ki = tuning::wheel_pi_ki * c.ki_scale;
    g.ks_v = tuning::wheel_ff_ks;
    g.kv_v_per_mps = tuning::wheel_ff_kv;
    g.ka_v_per_mps2 = tuning::wheel_ff_ka;
    g.max_volts = tuning::motor_rail_volts;   // no cap below the rail (profiles stay under ~6 V anyway)
    g.max_integrator_volts = tuning::wheel_pi_max_integrator_volts;
    g.reverse_freeze_s = tuning::wheel_pi_reverse_freeze_s;
    return g;
}

// ---------------------------------------------------------------- shared state
portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
void crit_enter(void* ctx) { portENTER_CRITICAL(static_cast<portMUX_TYPE*>(ctx)); }
void crit_exit(void* ctx) { portEXIT_CRITICAL(static_cast<portMUX_TYPE*>(ctx)); }

hal::EspSystemClock s_clock;
hal::EspUdpLink s_link;
bool s_link_ok = false;
hal::EspI2cBus s_i2c;
hal::EspPwmOutput s_pwm_left;
hal::EspPwmOutput s_pwm_right;
hal::EspPcntCounter s_pcnt_left;
hal::EspPcntCounter s_pcnt_right;
drivers::expander_driver s_expander;
drivers::motor_driver s_motors;
drivers::encoders_driver s_encoders;
perabot::control::wheel_pi s_pi_left;
perabot::control::wheel_pi s_pi_right;

core::mailbox<core::dir_request> s_dir_req;
core::mailbox<core::dir_applied> s_dir_applied;
std::atomic<bool> s_stby_want{false};
std::atomic<bool> s_start_request{false};
TaskHandle_t s_sensor_io_handle = nullptr;

core::telem_channel s_ch_ctrl{core::task_id::task_ctrl};
core::telem_channel s_ch_io{core::task_id::task_sensor_io};
core::telem_channel s_ch_telem{core::task_id::task_telem};
core::telem_channel* const s_channels[] = {&s_ch_ctrl, &s_ch_io, &s_ch_telem};

TickType_t ticks_at_least_one(uint32_t ms) {
    const TickType_t t = pdMS_TO_TICKS(ms);
    return (t > 0) ? t : 1;
}

// Per-task loop health over one stats window; owned by that task only.
struct loop_window {
    uint32_t max_exec_us = 0u;
    uint32_t max_jitter_us = 0u;
    uint32_t late = 0u;
    uint64_t window_start_us = 0ull;

    void record(uint64_t period_us, uint64_t nominal_us, uint64_t late_us, uint64_t exec_us, bool late_only = false) {
        uint64_t jitter = 0ull;
        if (period_us > nominal_us) {
            jitter = period_us - nominal_us;
        } else if (!late_only) {
            jitter = nominal_us - period_us;
        }
        if (exec_us > max_exec_us) max_exec_us = static_cast<uint32_t>(exec_us);
        if (jitter > max_jitter_us) max_jitter_us = static_cast<uint32_t>(jitter);
        if (period_us > late_us) ++late;
    }

    bool due(uint64_t now_us) const { return now_us - window_start_us >= timing::telem_stats_period_us; }

    void publish(uint64_t now_us, core::telem_channel& ch) {
        core::telem_loop_stats st{};
        st.max_exec_us = max_exec_us;
        st.max_jitter_us = max_jitter_us;
        st.late_count = late;
        st.ring_dropped = ch.dropped();
        st.stack_free_bytes = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
        (void)ch.push(now_us, core::telem_record_type::loop_stats, &st, sizeof(st));
        *this = loop_window{};
        window_start_us = now_us;
    }
};

void push_health(core::telem_channel& ch, uint64_t now_us, const core::health_report& rep) {
    core::telem_device_health h{};
    h.dev_id = static_cast<uint8_t>(rep.dev_id);
    h.state = static_cast<uint8_t>(rep.state);
    h.error_count = rep.error_count;
    h.drop_count = rep.drop_count;
    h.last_sample_age_us = (rep.last_sample_us > 0ull && now_us >= rep.last_sample_us)
                               ? static_cast<uint32_t>(now_us - rep.last_sample_us)
                               : 0u;
    (void)ch.push(now_us, core::telem_record_type::device_health, &h, sizeof(h));
}

constexpr float k_m_per_count_l = core::k_pi * geometry::wheel_diameter_m / geometry::encoder_cpr_left;
constexpr float k_m_per_count_r = core::k_pi * geometry::wheel_diameter_m / geometry::encoder_cpr_right;

// ---------------------------------------------------------------- per-move quick summary (UART check, no PC needed)
// The full analysis is tools/wheel_loop_plot.py on the wheel_loop records.
struct move_stats {
    float sq_err_l = 0.0f;     // speed error^2 sum while the profile runs
    float sq_err_r = 0.0f;
    uint32_t n = 0u;
    float end_err_l_m = 0.0f;  // wheel distance - profile distance when the profile ends
    float end_err_r_m = 0.0f;
    uint32_t dir_flips = 0u;   // direction handshakes during the move (reverse braking)

    void reset() { *this = move_stats{}; }
};

move_stats s_stats;  // CTRL only

int32_t mm(float m) { return static_cast<int32_t>(std::lround(m * 1000.0f)); }

// ---------------------------------------------------------------- CTRL (core 1)
void ctrl_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;
    uint32_t tick = 0u;

    bench_phase ph = bench_phase::waiting;
    uint32_t move_idx = 0u;       // index of the current or next move
    uint64_t phase_start_us = 0ull;
    uint64_t rest_us = k_rest_us;
    uint64_t move_start_us = 0ull;
    int32_t start_count_l = 0;
    int32_t start_count_r = 0;
    bool was_pending = false;

    auto halt = [&](uint64_t now_us, const char* why) {
        ph = bench_phase::halted;
        s_motors.safe();
        s_stby_want.store(false);
        (void)s_ch_ctrl.push_text(now_us, why);
        if (s_sensor_io_handle != nullptr) xTaskNotifyGive(s_sensor_io_handle);
    };

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_ctrl_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;
        const float dt_s = static_cast<float>(period_us) * 1e-6f;

        const core::wheel_sample ws = s_encoders.step(now_us);

        if (ph != bench_phase::halted && gpio_get_level(static_cast<gpio_num_t>(pins::abort_btn_gpio)) == 0) {
            halt(now_us, "ABORT button: motors off, STBY low");
        }

        // ---- sequencer
        if ((ph == bench_phase::waiting || ph == bench_phase::done) && s_start_request.exchange(false)) {
            ph = bench_phase::rest;
            move_idx = 0u;
            phase_start_us = now_us;
            rest_us = k_first_rest_us;  // STBY settles, the robot is still
            s_stby_want.store(true);
            xTaskNotifyGive(s_sensor_io_handle);
            (void)s_ch_ctrl.push_text(now_us, "START: 10 moves fwd/back, stand clear");
        }
        if (ph == bench_phase::rest && now_us - phase_start_us >= rest_us) {
            rest_us = k_rest_us;
            if (move_idx < k_move_count) {
                const bench_config& c = k_configs[move_idx / 2u];
                s_encoders.set_speed_window(c.speed_window);
                s_pi_left.set_gains(gains_for(c));
                s_pi_right.set_gains(gains_for(c));
                s_pi_left.reset();
                s_pi_right.reset();
                s_stats.reset();
                ph = bench_phase::move;
                phase_start_us = now_us;
                move_start_us = now_us;
                start_count_l = ws.left_count;
                start_count_r = ws.right_count;
                char line[core::k_telem_text_max];
                std::snprintf(line, sizeof(line), "m%" PRIu32 " %s %s %d mm/s %d mm/s2 %d mm", move_idx + 1u, c.name,
                              (move_idx % 2u == 0u) ? "fwd" : "back", static_cast<int>(mm(c.speed_mps)),
                              static_cast<int>(mm(c.accel_mps2)), static_cast<int>(mm(c.dist_m)));
                (void)s_ch_ctrl.push_text(now_us, line);
            } else {
                ph = bench_phase::done;
                s_stby_want.store(false);
                xTaskNotifyGive(s_sensor_io_handle);
                (void)s_ch_ctrl.push_text(now_us, "DONE: button 2 repeats, ABORT stops");
            }
        }

        // ---- profile (signed: odd moves drive back)
        const bench_config& cfg = k_configs[(move_idx < k_move_count ? move_idx : k_move_count - 1u) / 2u];
        const float sign = (move_idx % 2u == 0u) ? 1.0f : -1.0f;
        const float t_move_s = static_cast<float>(now_us - move_start_us) * 1e-6f;
        float target_mps = 0.0f;
        float target_pos_m = 0.0f;
        if (ph == bench_phase::move || ph == bench_phase::settle) {
            const profile_point p = profile_at(cfg, t_move_s);
            target_pos_m = sign * p.pos_m;
            if (ph == bench_phase::move) target_mps = sign * p.speed_mps;
            if (ph == bench_phase::move && p.finished) {
                ph = bench_phase::settle;
                phase_start_us = now_us;
            }
        }
        const float pos_l_m = static_cast<float>(ws.left_count - start_count_l) * k_m_per_count_l;
        const float pos_r_m = static_cast<float>(ws.right_count - start_count_r) * k_m_per_count_r;

        // ---- wheel loops: only while the profile runs; settle and rest coast with a clean controller
        float volts_l = 0.0f;
        float volts_r = 0.0f;
        if (ph == bench_phase::move) {
            volts_l = s_pi_left.step(target_mps, ws.left_speed_mps, pos_l_m, dt_s);
            volts_r = s_pi_right.step(target_mps, ws.right_speed_mps, pos_r_m, dt_s);
            const float el = target_mps - ws.left_speed_mps;
            const float er = target_mps - ws.right_speed_mps;
            s_stats.sq_err_l += el * el;
            s_stats.sq_err_r += er * er;
            ++s_stats.n;
        } else {
            s_pi_left.reset();
            s_pi_right.reset();
        }

        // ---- motors
        drivers::motor_step_output out{};
        if (ph != bench_phase::halted) {
            core::wheel_target target{};
            target.issue_time_us = now_us;
            target.left_speed_mps = target_mps;
            target.right_speed_mps = target_mps;
            out = s_motors.apply_wheel_targets(target, volts_l, volts_r, dt_s, now_us, s_pi_left.is_frozen(),
                                               s_pi_right.is_frozen());
            const bool pending = out.dir_pending_left || out.dir_pending_right;
            if (pending) {
                xTaskNotifyGive(s_sensor_io_handle);
                if (!was_pending && ph == bench_phase::move && t_move_s > 0.05f) ++s_stats.dir_flips;
            }
            was_pending = pending;
            s_motors.step(now_us);
            if (out.dir_timeout_fault || s_motors.health().state == core::health_state::health_failed) {
                halt(now_us, "FAULT: direction handshake timed out (>20 ms)");
            }
        }

        // ---- one record per tick while the sequence runs
        if (ph == bench_phase::move || ph == bench_phase::settle || ph == bench_phase::rest) {
            core::telem_wheel_loop_sample w{};
            w.move = static_cast<uint16_t>(ph == bench_phase::rest ? move_idx : move_idx + 1u);
            w.phase = static_cast<uint8_t>(ph);
            w.config = static_cast<uint8_t>(move_idx / 2u);
            w.t_move_us = static_cast<uint32_t>(now_us - move_start_us);
            w.target_mps = target_mps;
            w.target_pos_m = target_pos_m;
            w.pos_left_m = pos_l_m;
            w.pos_right_m = pos_r_m;
            w.speed_left_mps = ws.left_speed_mps;
            w.speed_right_mps = ws.right_speed_mps;
            w.volts_left = volts_l;
            w.volts_right = volts_r;
            w.integ_left_v = s_pi_left.integrator_volts();
            w.integ_right_v = s_pi_right.integrator_volts();
            (void)s_ch_ctrl.push(now_us, core::telem_record_type::wheel_loop_sample, &w, sizeof(w));
        }

        // ---- profile just ended: remember the position error at that moment
        if (ph == bench_phase::settle && phase_start_us == now_us) {
            s_stats.end_err_l_m = pos_l_m - target_pos_m;
            s_stats.end_err_r_m = pos_r_m - target_pos_m;
        }

        // ---- end of settle: summary line, then rest
        if (ph == bench_phase::settle && now_us - phase_start_us >= k_settle_us) {
            const float n = static_cast<float>(s_stats.n > 0u ? s_stats.n : 1u);
            char line[core::k_telem_text_max];
            std::snprintf(line, sizeof(line), "m%" PRIu32 " rms %d/%d end %+d/%+d set %+d/%+d d%" PRIu32,
                          move_idx + 1u, static_cast<int>(mm(std::sqrt(s_stats.sq_err_l / n))),
                          static_cast<int>(mm(std::sqrt(s_stats.sq_err_r / n))),
                          static_cast<int>(mm(s_stats.end_err_l_m)), static_cast<int>(mm(s_stats.end_err_r_m)),
                          static_cast<int>(mm(pos_l_m - target_pos_m)), static_cast<int>(mm(pos_r_m - target_pos_m)),
                          s_stats.dir_flips);
            (void)s_ch_ctrl.push_text(now_us, line);
            ph = bench_phase::rest;
            phase_start_us = now_us;
            ++move_idx;
        }

        // ---- live plot in telem_rx.py (100 Hz)
        if (++tick % tuning::telem_ctrl_decimation == 0u) {
            core::telem_ctrl_snapshot s{};
            s.target_left_mps = target_mps;
            s.target_right_mps = target_mps;
            s.meas_left_mps = ws.left_speed_mps;
            s.meas_right_mps = ws.right_speed_mps;
            s.duty_left = out.left_duty01;
            s.duty_right = out.right_duty01;
            s.exec_us = static_cast<uint32_t>(s_clock.now_us() - now_us);
            s.period_us = static_cast<uint32_t>(period_us);
            s.mode = static_cast<uint8_t>(ph);
            (void)s_ch_ctrl.push(now_us, core::telem_record_type::ctrl_snapshot, &s, sizeof(s));
        }

        win.record(period_us, timing::ctrl_period_us, k_ctrl_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            push_health(s_ch_ctrl, now_us, s_motors.health());
            push_health(s_ch_ctrl, now_us, s_encoders.health());
            win.publish(now_us, s_ch_ctrl);
        }
    }
}

// ---------------------------------------------------------------- SENSOR_IO (core 0)
void sensor_io_task(void*) {
    uint32_t last_req_id = 0u;
    bool stby_applied = false;
    uint64_t prev_us = s_clock.now_us();
    uint64_t last_btn_us = 0ull;
    uint8_t last_buttons = 0xFFu;
    loop_window win{};
    win.window_start_us = prev_us;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, ticks_at_least_one(k_io_wait_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        core::dir_request req{};
        if (s_dir_req.read(req) && req.req_id != last_req_id) {
            const uint64_t t0 = s_clock.now_us();
            core::dir_applied applied{};
            (void)s_expander.apply_direction(req, applied, t0);
            const uint64_t t1 = s_clock.now_us();
            s_dir_applied.write(applied);
            last_req_id = req.req_id;

            core::telem_dir_event ev{};
            ev.req_id = req.req_id;
            ev.latency_us = (t1 >= req.issue_time_us) ? static_cast<uint32_t>(t1 - req.issue_time_us) : 0u;
            ev.i2c_write_us = static_cast<uint32_t>(t1 - t0);
            ev.left_dir = static_cast<int8_t>(applied.left_dir);
            ev.right_dir = static_cast<int8_t>(applied.right_dir);
            ev.ok = applied.ok ? 1u : 0u;
            (void)s_ch_io.push(now_us, core::telem_record_type::dir_event, &ev, sizeof(ev));
        }

        const bool want = s_stby_want.load();
        if (want != stby_applied && s_expander.set_stby(want)) {
            stby_applied = want;
        }

        // Touch button 2 (B7) at 50 Hz: a press (released -> touched edge) starts the sequence.
        // Every raw change is reported so the touched level (pins::mcp_btn_active_high) can be checked.
        if (now_us - last_btn_us >= timing::btn_poll_period_us) {
            last_btn_us = now_us;
            uint8_t gpiob = 0u;
            if (s_i2c.read_reg(pins::mcp23017_addr, k_mcp_gpiob_reg, &gpiob, 1u)) {
                const uint8_t raw = gpiob & (pins::mcp_btn_task1_bit | pins::mcp_btn_task2_bit);
                const uint8_t touched = pins::mcp_btn_active_high ? raw : static_cast<uint8_t>(~raw & (pins::mcp_btn_task1_bit | pins::mcp_btn_task2_bit));
                if (raw != last_buttons) {  // first read too: shows the idle (untouched) level
                    char msg[48];
                    std::snprintf(msg, sizeof(msg), "%s raw B6 %u B7 %u", last_buttons == 0xFFu ? "buttons idle" : "buttons", (raw & pins::mcp_btn_task1_bit) ? 1u : 0u,
                                  (raw & pins::mcp_btn_task2_bit) ? 1u : 0u);
                    (void)s_ch_io.push_text(now_us, msg);
                    ESP_LOGI(k_tag, "%s", msg);
                    const bool was_touched = pins::mcp_btn_active_high ? (last_buttons & pins::mcp_btn_task2_bit) != 0u
                                                                       : (last_buttons & pins::mcp_btn_task2_bit) == 0u;
                    if (last_buttons != 0xFFu && !was_touched && (touched & pins::mcp_btn_task2_bit) != 0u) {
                        s_start_request.store(true);
                        (void)s_ch_io.push_text(now_us, "touch button 2 pressed");
                    }
                }
                last_buttons = raw;
            }
        }

        s_expander.step(now_us);

        win.record(period_us, k_io_wait_ms * 1000ull, k_io_late_us, s_clock.now_us() - now_us, true);
        if (win.due(now_us)) {
            push_health(s_ch_io, now_us, s_expander.health());
            win.publish(now_us, s_ch_io);
        }
    }
}

// ---------------------------------------------------------------- TELEM (core 0)
const char* source_name(uint8_t id) {
    switch (static_cast<core::task_id>(id)) {
        case core::task_id::task_ctrl: return "CTRL";
        case core::task_id::task_sensor_io: return "IO";
        case core::task_id::task_telem: return "TELEM";
        default: return "?";
    }
}

const char* device_name(uint8_t id) {
    switch (static_cast<core::device_id>(id)) {
        case core::device_id::dev_motors: return "motors";
        case core::device_id::dev_encoders: return "encoders";
        case core::device_id::dev_expander: return "expander";
        default: return "device";
    }
}

// UART copy of the slow records, so the bench is readable with no PC tool too.
void print_record(const core::log_record& rec) {
    switch (static_cast<core::telem_record_type>(rec.record_type)) {
        case core::telem_record_type::loop_stats: {
            core::telem_loop_stats st{};
            std::memcpy(&st, rec.payload, sizeof(st));
            if (st.late_count != 0u || st.ring_dropped != 0u) {  // quiet unless something is wrong
                std::printf("%-5s late %" PRIu32 "  dropped %" PRIu32 "  exec max %" PRIu32 " us\n",
                            source_name(rec.source_id), st.late_count, st.ring_dropped, st.max_exec_us);
            }
            break;
        }
        case core::telem_record_type::device_health: {
            core::telem_device_health h{};
            std::memcpy(&h, rec.payload, sizeof(h));
            if (h.state != 0u || h.error_count != 0u) {
                std::printf("  %s %s errors %" PRIu32 " drops %" PRIu32 "\n", device_name(h.dev_id),
                            h.state == 1u ? "DEGRADED" : "FAILED", h.error_count, h.drop_count);
            }
            break;
        }
        case core::telem_record_type::text:
            std::printf("  [%s] %.48s\n", source_name(rec.source_id), reinterpret_cast<const char*>(rec.payload));
            break;
        default:
            break;
    }
}

void telem_task(void*) {
    core::telem_frame_builder frame;
    uint32_t frame_seq = 0u;
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    uint64_t last_link_print_us = 0ull;
    loop_window win{};
    win.window_start_us = prev_us;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(static_cast<uint32_t>(timing::telem_frame_period_us / 1000ull)));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        s_link.poll(now_us);
        const bool sending = s_link_ok && s_link.peer_ready();

        uint32_t dropped_total = 0u;
        for (core::telem_channel* ch : s_channels) dropped_total += ch->dropped();
        frame.begin(frame_seq, dropped_total);

        bool any = true;
        while (any) {
            any = false;
            for (core::telem_channel* ch : s_channels) {
                core::log_record rec{};
                if (!ch->pop(rec)) continue;
                any = true;
                print_record(rec);
                if (!sending) continue;
                if (frame.full()) {
                    const size_t len = frame.finish();
                    (void)s_link.send(frame.data(), len);
                    frame.begin(++frame_seq, dropped_total);
                }
                (void)frame.add(rec);
            }
        }
        if (sending && frame.record_count() > 0u) {
            const size_t len = frame.finish();
            (void)s_link.send(frame.data(), len);
            ++frame_seq;
        }

        if (s_link_ok && now_us - last_link_print_us >= 5000000ull) {
            last_link_print_us = now_us;
            std::printf("wifi: %s\n", s_link.peer_ready() ? "PC connected (logging)"
                                                         : (s_link.has_ip() ? "waiting for telem_rx.py" : "joining"));
        }

        win.record(period_us, timing::telem_frame_period_us, timing::telem_frame_period_us * 2ull,
                   s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            win = loop_window{};
            win.window_start_us = now_us;
        }
        std::fflush(stdout);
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
    const bool i2c_ok = s_i2c.init(pins::i2c0_port, pins::i2c0_sda_gpio, pins::i2c0_scl_gpio, pins::i2c0_freq_hz,
                                   timing::i2c_timeout_ms);
    const bool exp_ok = i2c_ok && s_expander.init(&s_i2c, pins::mcp23017_addr);

    const bool pwm_ok = s_pwm_left.init(pins::ledc_ch_motor_left, pins::motor_pwm_left_gpio, pins::motor_pwm_freq_hz,
                                        pins::pwm_resolution_bits, false) &&
                        s_pwm_right.init(pins::ledc_ch_motor_right, pins::motor_pwm_right_gpio,
                                         pins::motor_pwm_freq_hz, pins::pwm_resolution_bits, false);
    const bool pcnt_ok =
        s_pcnt_left.init(pins::pcnt_unit_left, pins::enc_left_a_gpio, pins::enc_left_b_gpio, k_glitch_filter_ns) &&
        s_pcnt_right.init(pins::pcnt_unit_right, pins::enc_right_a_gpio, pins::enc_right_b_gpio, k_glitch_filter_ns);

    const bool motors_ok = pwm_ok && s_motors.init(&s_pwm_left, &s_pwm_right, &s_dir_req, &s_dir_applied);
    const bool enc_ok = pcnt_ok && s_encoders.init(&s_pcnt_left, &s_pcnt_right, nullptr);
    if (motors_ok) {
        s_motors.set_rail_voltage(tuning::motor_rail_volts);
        s_motors.set_slew_limit(k_no_slew_duty_per_s);  // wheel_pi output goes straight to the motor
        s_motors.set_deadband(0.0f, 0.0f);              // stiction is in wheel_pi's ks feedforward
        s_motors.set_reverse_threshold(tuning::motor_reverse_volts);
    }

    ESP_LOGI(k_tag, "init: abort=%d i2c=%d expander=%d pwm=%d pcnt=%d motors=%d encoders=%d", abort_ok, i2c_ok,
             exp_ok, pwm_ok, pcnt_ok, motors_ok, enc_ok);
    return abort_ok && exp_ok && motors_ok && enc_ok;
}

}  // namespace

extern "C" void app_main(void) {
    s_dir_req.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_dir_applied.set_critical_hooks(crit_enter, crit_exit, &s_mux);

    vTaskDelay(pdMS_TO_TICKS(300));
    if (!init_hardware()) {
        s_motors.safe();
        s_expander.safe();
        ESP_LOGE(k_tag, "init failed: nothing will move. Check wiring and the line above.");
        return;
    }

    s_link_ok = s_link.init(k_ssid, k_password, tuning::telem_udp_port);
    if (s_link_ok) {
        ESP_LOGI(k_tag, "DEBUG build: WiFi telemetry on. Run: python tools/telem_rx.py --no-plot");
    } else {
#if defined(CONFIG_PERABOT_TELEM_WIFI)
        ESP_LOGE(k_tag, "WiFi init failed (empty SSID in sdkconfig.wifi?). UART summaries only.");
#else
        ESP_LOGI(k_tag, "competition build: radio not built in. UART summaries only (no wheel_loop_plot.py data).");
#endif
    }
    ESP_LOGI(k_tag, "Wheel loop bench: %u moves. ff ks %.2f kv %.2f ka %.2f, PI kp %.1f ki %.0f. Touch B7 to start.",
             static_cast<unsigned>(k_move_count), static_cast<double>(tuning::wheel_ff_ks),
             static_cast<double>(tuning::wheel_ff_kv), static_cast<double>(tuning::wheel_ff_ka),
             static_cast<double>(tuning::wheel_pi_kp), static_cast<double>(tuning::wheel_pi_ki));
    ESP_LOGI(k_tag, "Summary per move: mN rms L/R mm/s  end L/R mm (profile end)  set L/R mm (after 0.5 s)  dN dir flips");

    // SENSOR_IO first so its handle exists before CTRL can notify it.
    (void)xTaskCreatePinnedToCore(sensor_io_task, "SENSOR_IO", timing::stack_bytes_sensor_io, nullptr,
                                  timing::prio_sensor_io, &s_sensor_io_handle, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(telem_task, "TELEM", timing::stack_bytes_telem, nullptr, timing::prio_telem,
                                  nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(ctrl_task, "CTRL", timing::stack_bytes_ctrl, nullptr, timing::prio_ctrl, nullptr,
                                  timing::core_ctrl);
}
