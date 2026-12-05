// L2 step 4a-2: motor identification bench (open-loop voltage steps), after P. Harrison's feedforward method.
// Measures per wheel: steady speed vs volts (-> Km and bias) and the first-order time constant Tm.
// ROBOT ON THE FLOOR with ~1 m of clear straight space (or wheels off the ground for the unloaded numbers).
// Touch task button 2 (B7) to start (again after "done" to repeat). ABORT (GPIO0) stops everything.
//
// Sequence: for each test voltage V: +V for 1 s (forward), brake 1.2 s, -V for 1 s (back), brake 1.2 s.
// Both wheels get the same voltage, open loop: no controller, no deadband boost, no slew limit, so the
// motors see a clean voltage step. Forward and back runs keep the robot near where it started.
//
// CTRL (core 1, 5 ms): encoders -> sequencer -> motor_driver -> PWM; one motor_id record per tick
//   (raw counts) for tools/motor_fit.py, and a one-line summary per run (steady speed, 63 % rise time).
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

namespace {

namespace pins = perabot::config::pins;
namespace geometry = perabot::config::geometry;
namespace timing = perabot::config::timing;
namespace tuning = perabot::config::tuning;
namespace core = perabot::core;
namespace hal = perabot::hal;
namespace drivers = perabot::drivers;

constexpr const char* k_tag = "l2_motor_id";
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
// Volts at the motor (duty = volts / motor_rail_volts). Above ~4 V the wheels may slip at the start
// (Harrison); motor_fit.py fits Km/bias on all and Tm on the lower ones by default.
constexpr float k_test_volts[] = {1.0f, 1.5f, 2.0f, 2.5f, 3.0f, 3.5f, 4.0f, 5.0f};
constexpr uint32_t k_level_count = sizeof(k_test_volts) / sizeof(k_test_volts[0]);
constexpr uint32_t k_run_count = 2u * k_level_count;   // each level forward, then back
constexpr uint64_t k_run_us = 1000000ull;              // >= 5 time constants if Tm <= 0.2 s
constexpr uint64_t k_rest_us = 1200000ull;             // brake to standstill before the next step
constexpr float k_step_slew_duty_per_s = 1000.0f;      // effectively no slew limit: a clean step
constexpr size_t k_max_samples = 240u;                 // 1 s at 5 ms plus margin
constexpr size_t k_steady_samples = 60u;               // last 0.3 s of a run = steady state
constexpr size_t k_diff_half = 2u;                     // speed by central difference over +-2 ticks (20 ms)

enum class id_phase : uint8_t { waiting = 0, run = 1, rest = 2, done = 3, halted = 4 };

float run_volts(uint32_t run_idx) {
    const float v = k_test_volts[run_idx / 2u];
    return (run_idx % 2u == 0u) ? v : -v;
}

// Placeholder speed for motor_driver: only its sign and non-zero-ness matter (direction + "drive").
float nominal_speed(float volts) {
    return (volts > 0.0f) ? 0.1f : (volts < 0.0f) ? -0.1f : 0.0f;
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

// ---------------------------------------------------------------- per-run quick summary (UART check, no PC needed)
// The real fit is tools/motor_fit.py on the motor_id records; this only shows the numbers are sane.
struct run_log {
    uint32_t t_us[k_max_samples];
    int32_t count_l[k_max_samples];
    int32_t count_r[k_max_samples];
    size_t n = 0u;
    int32_t step_l = -1;   // first sample with the left wheel's duty applied (after the direction handshake)
    int32_t step_r = -1;

    void reset() {
        n = 0u;
        step_l = -1;
        step_r = -1;
    }

    void add(uint32_t t, int32_t cl, int32_t cr, bool driving_l, bool driving_r) {
        if (n >= k_max_samples) return;
        if (driving_l && step_l < 0) step_l = static_cast<int32_t>(n);
        if (driving_r && step_r < 0) step_r = static_cast<int32_t>(n);
        t_us[n] = t;
        count_l[n] = cl;
        count_r[n] = cr;
        ++n;
    }
};

run_log s_run;  // CTRL only

constexpr float k_m_per_count_l = core::k_pi * geometry::wheel_diameter_m / geometry::encoder_cpr_left;
constexpr float k_m_per_count_r = core::k_pi * geometry::wheel_diameter_m / geometry::encoder_cpr_right;

// Steady speed (mm/s, last 0.3 s) and 63 % rise time (ms from the applied step) of one wheel.
void wheel_summary(const int32_t* counts, int32_t step, float m_per_count, int32_t& v_mm_s, int32_t& t63_ms) {
    v_mm_s = 0;
    t63_ms = -1;
    const size_t n = s_run.n;
    if (n < k_steady_samples + 2u || step < 0) return;
    const size_t a = n - 1u - k_steady_samples;
    const size_t b = n - 1u;
    const float dt_s = static_cast<float>(s_run.t_us[b] - s_run.t_us[a]) * 1e-6f;
    if (dt_s <= 0.0f) return;
    const float v_ss = static_cast<float>(counts[b] - counts[a]) * m_per_count / dt_s;
    v_mm_s = static_cast<int32_t>(std::lround(v_ss * 1000.0f));
    if (std::fabs(v_ss) < 0.01f) return;  // did not move: below the stiction voltage
    for (size_t i = static_cast<size_t>(step) + k_diff_half; i + k_diff_half < n; ++i) {
        const float span_s = static_cast<float>(s_run.t_us[i + k_diff_half] - s_run.t_us[i - k_diff_half]) * 1e-6f;
        if (span_s <= 0.0f) continue;
        const float v = static_cast<float>(counts[i + k_diff_half] - counts[i - k_diff_half]) * m_per_count / span_s;
        if (v / v_ss >= 0.632f) {
            t63_ms = static_cast<int32_t>((s_run.t_us[i] - s_run.t_us[static_cast<size_t>(step)]) / 1000u);
            return;
        }
    }
}

// ---------------------------------------------------------------- CTRL (core 1)
void ctrl_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;
    uint32_t tick = 0u;

    id_phase ph = id_phase::waiting;
    uint32_t run_idx = 0u;        // index of the current or next run
    uint64_t phase_start_us = 0ull;

    auto halt = [&](uint64_t now_us, const char* why) {
        ph = id_phase::halted;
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

        if (ph != id_phase::halted && gpio_get_level(static_cast<gpio_num_t>(pins::abort_btn_gpio)) == 0) {
            halt(now_us, "ABORT button: motors off, STBY low");
        }

        // ---- sequencer
        if ((ph == id_phase::waiting || ph == id_phase::done) && s_start_request.exchange(false)) {
            ph = id_phase::rest;  // a rest first: STBY settles, the robot is still
            run_idx = 0u;
            phase_start_us = now_us;
            s_stby_want.store(true);
            xTaskNotifyGive(s_sensor_io_handle);
            (void)s_ch_ctrl.push_text(now_us, "START: 16 voltage steps, stand clear");
        }
        if (ph == id_phase::rest && now_us - phase_start_us >= k_rest_us) {
            if (run_idx < k_run_count) {
                ph = id_phase::run;
                phase_start_us = now_us;
                s_run.reset();
            } else {
                ph = id_phase::done;
                s_stby_want.store(false);
                xTaskNotifyGive(s_sensor_io_handle);
                (void)s_ch_ctrl.push_text(now_us, "DONE: button 2 repeats, ABORT stops");
            }
        }

        const float volts = (ph == id_phase::run) ? run_volts(run_idx) : 0.0f;

        // ---- motors (open loop)
        drivers::motor_step_output out{};
        if (ph != id_phase::halted) {
            core::wheel_target target{};
            target.issue_time_us = now_us;
            target.left_speed_mps = nominal_speed(volts);
            target.right_speed_mps = nominal_speed(volts);
            out = s_motors.apply_wheel_targets(target, volts, volts, dt_s, now_us, false, false);
            if (out.dir_pending_left || out.dir_pending_right) {
                xTaskNotifyGive(s_sensor_io_handle);
            }
            s_motors.step(now_us);
            if (out.dir_timeout_fault || s_motors.health().state == core::health_state::health_failed) {
                halt(now_us, "FAULT: direction handshake timed out (>20 ms)");
            }
        }

        const uint32_t t_run_us = (ph == id_phase::run || ph == id_phase::rest)
                                      ? static_cast<uint32_t>(now_us - phase_start_us)
                                      : 0u;
        if (ph == id_phase::run) {
            s_run.add(t_run_us, ws.left_count, ws.right_count, out.left_duty01 > 0.0f, out.right_duty01 > 0.0f);
        }

        // ---- one record per tick while the sequence runs
        if (ph == id_phase::run || ph == id_phase::rest) {
            core::telem_motor_id_sample m{};
            m.run = (ph == id_phase::run) ? run_idx + 1u : run_idx;  // a rest belongs to the run before it
            m.t_run_us = t_run_us;
            m.count_left = ws.left_count;
            m.count_right = ws.right_count;
            m.volts_left = volts;
            m.volts_right = volts;
            m.duty_left = out.left_duty01 * (s_motors.applied_left_dir() == core::dir_state::dir_rev ? -1.0f : 1.0f);
            m.duty_right = out.right_duty01 * (s_motors.applied_right_dir() == core::dir_state::dir_rev ? -1.0f : 1.0f);
            m.speed_left_mps = ws.left_speed_mps;
            m.speed_right_mps = ws.right_speed_mps;
            m.phase = static_cast<uint8_t>(ph);
            m.flags = static_cast<uint8_t>((out.dir_pending_left ? 1u : 0u) | (out.dir_pending_right ? 2u : 0u));
            (void)s_ch_ctrl.push(now_us, core::telem_record_type::motor_id_sample, &m, sizeof(m));
        }

        // ---- end of a run: summary line, then rest
        if (ph == id_phase::run && now_us - phase_start_us >= k_run_us) {
            int32_t vl = 0, tl = -1, vr = 0, tr = -1;
            wheel_summary(s_run.count_l, s_run.step_l, k_m_per_count_l, vl, tl);
            wheel_summary(s_run.count_r, s_run.step_r, k_m_per_count_r, vr, tr);
            const int32_t v10 = static_cast<int32_t>(std::lround(volts * 10.0f));
            char line[core::k_telem_text_max];
            std::snprintf(line, sizeof(line), "r%02" PRIu32 " %c%" PRId32 ".%" PRId32 "V L%+5" PRId32 " %3" PRId32
                          "ms R%+5" PRId32 " %3" PRId32 "ms",
                          run_idx + 1u, v10 < 0 ? '-' : '+', std::abs(v10) / 10, std::abs(v10) % 10, vl, tl, vr, tr);
            (void)s_ch_ctrl.push_text(now_us, line);
            ph = id_phase::rest;
            phase_start_us = now_us;
            ++run_idx;
        }

        // ---- live plot in telem_rx.py (wheel speeds and duty at 100 Hz)
        if (++tick % tuning::telem_ctrl_decimation == 0u) {
            core::telem_ctrl_snapshot s{};
            s.meas_left_mps = ws.left_speed_mps;
            s.meas_right_mps = ws.right_speed_mps;
            s.duty_left = out.left_duty01;
            s.duty_right = out.right_duty01;
            s.target_left_mps = volts / tuning::motor_rail_volts;   // commanded duty (open loop)
            s.target_right_mps = volts / tuning::motor_rail_volts;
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
        s_motors.set_slew_limit(k_step_slew_duty_per_s);  // clean voltage steps
        s_motors.set_deadband(0.0f, 0.0f);                // exact volts, even below stiction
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
        ESP_LOGI(k_tag, "competition build: radio not built in. UART summaries only (no motor_fit.py data).");
#endif
    }
    ESP_LOGI(k_tag, "Motor ID bench: %u steps %.1f..%.1f V at a %.1f V rail. Touch task button 2 (B7) to start.",
             static_cast<unsigned>(k_run_count), static_cast<double>(k_test_volts[0]),
             static_cast<double>(k_test_volts[k_level_count - 1u]), static_cast<double>(tuning::motor_rail_volts));
    ESP_LOGI(k_tag, "Summary per run: rNN +V.VV  L <steady mm/s> <63%% rise ms>  R ...   (-1 ms = did not move)");

    // SENSOR_IO first so its handle exists before CTRL can notify it.
    (void)xTaskCreatePinnedToCore(sensor_io_task, "SENSOR_IO", timing::stack_bytes_sensor_io, nullptr,
                                  timing::prio_sensor_io, &s_sensor_io_handle, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(telem_task, "TELEM", timing::stack_bytes_telem, nullptr, timing::prio_telem,
                                  nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(ctrl_task, "CTRL", timing::stack_bytes_ctrl, nullptr, timing::prio_ctrl, nullptr,
                                  timing::core_ctrl);
}
