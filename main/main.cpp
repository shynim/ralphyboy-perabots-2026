// L2 Trial 1 IO bench, step 2: step 1 (real motors + encoders + expander, Trial-1-like motion) plus the
// 5 real sonars on their Trial 1 schedule, with WiFi telemetry.
// WHEELS OFF THE GROUND. ABORT (GPIO0) stops everything.
//
// CTRL (core 1, 5 ms, prio 20): real encoders -> fake planning/control (~300 us busy, stands in for the
//   estimator/planner/PI) -> real motor_driver -> PWM; posts dir_request and wakes SENSOR_IO.
//   Motion repeats every 10 s like Trial 1: cruise with steering, stop, spin in place, stop, back up, stop.
// SENSOR_IO (core 0, prio 20): sole I2C owner: dir_request -> port B -> dir_applied, STBY,
//   sonar slots (one ping at a time, >= 49 ms apart (~50 ms) so the last ping's sound has faded: F, L, R, F, FL, FR
//   ~300 ms cycle; max range 0.30 m; trigger via expander port A, echo width from MCPWM capture ticks; only the
//   pinged sensor's echo is listened to), 50 Hz button poll (stand-in for the ui driver),
//   expander readback/recovery every 100 ms.
// TELEM (core 0, prio 2): WiFi frames to tools/telem_rx.py + one UART line per task per second.
// Next steps add the real IMU and LiDAR tasks here at their Trial 1 rates.

#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "driver/gpio.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "capture.h"
#include "clock.h"
#include "encoders.h"
#include "expander.h"
#include "i2c.h"
#include "mailbox.h"
#include "motors.h"
#include "pcnt.h"
#include "pins.h"
#include "pwm.h"
#include "sonar.h"
#include "telem.h"
#include "timing.h"
#include "tuning.h"
#include "types.h"
#include "udp_link.h"

namespace {

namespace pins = perabot::config::pins;
namespace timing = perabot::config::timing;
namespace tuning = perabot::config::tuning;
namespace core = perabot::core;
namespace hal = perabot::hal;
namespace drivers = perabot::drivers;

constexpr const char* k_tag = "l2_t1_io";
constexpr size_t k_sonars = perabot::config::geometry::sonar_count;
constexpr uint32_t k_ctrl_period_ms = 5u;
constexpr uint32_t k_io_wait_ms = 5u;              // SENSOR_IO also wakes on its own every 5 ms
constexpr uint64_t k_ctrl_work_us = 300ull;        // stand-in for estimator + planner + PI
constexpr uint64_t k_ctrl_late_us = 6000ull;
constexpr uint64_t k_io_late_us = 10000ull;
constexpr uint32_t k_glitch_filter_ns = 1000u;
constexpr uint8_t k_mcp_gpiob_reg = 0x13u;         // MCP23017 GPIOB: task buttons B0/B1
constexpr uint64_t k_start_delay_us = 5000000ull;  // STBY low, nothing moves for the first 5 s

#if defined(CONFIG_PERABOT_TELEM_WIFI)
constexpr const char* k_ssid = CONFIG_PERABOT_TELEM_WIFI_SSID;
constexpr const char* k_password = CONFIG_PERABOT_TELEM_WIFI_PASSWORD;
#else
constexpr const char* k_ssid = "";
constexpr const char* k_password = "";
#endif

// ---------------------------------------------------------------- Trial-1-like motion (volts at a 6 V rail)
enum class phase : uint8_t { waiting, cruise, stop1, spin, stop2, back_up, stop3, halted };

constexpr float k_cruise_v = 1.8f;
constexpr float k_steer_v = 0.4f;
constexpr float k_spin_v = 1.8f;
constexpr float k_back_v = 1.5f;
constexpr uint64_t k_cycle_us = 10000000ull;

struct motion_cmd {
    phase ph;
    float left_v;
    float right_v;
};

motion_cmd motion_at(uint64_t since_start_us) {
    const uint64_t t = since_start_us % k_cycle_us;
    if (t < 6000000ull) {
        const float steer = k_steer_v * std::sinf(static_cast<float>(t) * 1e-6f * 2.0943951f);  // 3 s period
        return {phase::cruise, k_cruise_v + steer, k_cruise_v - steer};
    }
    if (t < 6500000ull) return {phase::stop1, 0.0f, 0.0f};
    if (t < 7500000ull) return {phase::spin, -k_spin_v, k_spin_v};
    if (t < 8000000ull) return {phase::stop2, 0.0f, 0.0f};
    if (t < 9000000ull) return {phase::back_up, -k_back_v, -k_back_v};
    return {phase::stop3, 0.0f, 0.0f};
}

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
hal::EspCaptureTimer s_echo[k_sonars];
drivers::sonar_array_driver s_sonars;

core::mailbox<core::dir_request> s_dir_req;
core::mailbox<core::dir_applied> s_dir_applied;
std::atomic<bool> s_stby_want{false};
TaskHandle_t s_sensor_io_handle = nullptr;

core::telem_channel s_ch_ctrl{core::task_id::task_ctrl};
core::telem_channel s_ch_io{core::task_id::task_sensor_io};
core::telem_channel s_ch_telem{core::task_id::task_telem};
core::telem_channel* const s_channels[] = {&s_ch_ctrl, &s_ch_io, &s_ch_telem};

TickType_t ticks_at_least_one(uint32_t ms) {
    const TickType_t t = pdMS_TO_TICKS(ms);
    return (t > 0) ? t : 1;
}

float busy_work(uint64_t until_us, float seed) {
    float acc = seed;
    while (s_clock.now_us() < until_us) {
        acc = acc * 0.999f + std::sinf(acc);
    }
    return acc;
}

// Per-task loop health over one stats window; owned by that task only.
// late_only: for event-driven loops (SENSOR_IO) an early wake is normal, so only lateness counts as jitter.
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

// ---------------------------------------------------------------- CTRL (core 1)
void ctrl_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    const uint64_t boot_us = s_clock.now_us();
    uint64_t prev_us = boot_us;
    uint64_t start_us = 0ull;
    loop_window win{};
    win.window_start_us = prev_us;
    uint32_t tick = 0u;
    float sink = 1.0f;
    bool halted = false;
    phase last_phase = phase::waiting;

    auto halt = [&](uint64_t now_us, const char* why) {
        halted = true;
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

        if (!halted && gpio_get_level(static_cast<gpio_num_t>(pins::abort_btn_gpio)) == 0) {
            halt(now_us, "ABORT button: motors off, STBY low");
        }

        motion_cmd cmd{phase::waiting, 0.0f, 0.0f};
        if (halted) {
            cmd.ph = phase::halted;
        } else if (now_us - boot_us >= k_start_delay_us) {
            if (start_us == 0ull) {
                start_us = now_us;
                s_stby_want.store(true);
                xTaskNotifyGive(s_sensor_io_handle);
                (void)s_ch_ctrl.push_text(now_us, "STBY high: motion starts");
            }
            cmd = motion_at(now_us - start_us);
        }
        if (cmd.ph != last_phase) {
            static constexpr const char* k_names[] = {"waiting", "cruise", "stop", "spin left", "stop",
                                                      "back up", "stop", "halted"};
            (void)s_ch_ctrl.push_text(now_us, k_names[static_cast<uint8_t>(cmd.ph)]);
            last_phase = cmd.ph;
        }

        drivers::motor_step_output out{};
        if (!halted) {
            core::wheel_target target{};
            target.issue_time_us = now_us;
            target.left_speed_mps = nominal_speed(cmd.left_v);
            target.right_speed_mps = nominal_speed(cmd.right_v);
            out = s_motors.apply_wheel_targets(target, cmd.left_v, cmd.right_v, dt_s, now_us, false, false);
            if (out.dir_pending_left || out.dir_pending_right) {
                xTaskNotifyGive(s_sensor_io_handle);
            }
            s_motors.step(now_us);
            if (out.dir_timeout_fault || s_motors.health().state == core::health_state::health_failed) {
                halt(now_us, "FAULT: direction handshake timed out (>20 ms)");
            }
        }

        sink = busy_work(s_clock.now_us() + k_ctrl_work_us, sink);  // fake estimator/planner/PI

        if (++tick % tuning::telem_ctrl_decimation == 0u) {
            core::telem_ctrl_snapshot s{};
            s.meas_left_mps = ws.left_speed_mps;
            s.meas_right_mps = ws.right_speed_mps;
            s.duty_left = s_motors.last_left_duty() * static_cast<float>(static_cast<int8_t>(s_motors.applied_left_dir()) == -1 ? -1 : 1);
            s.duty_right = s_motors.last_right_duty() * static_cast<float>(static_cast<int8_t>(s_motors.applied_right_dir()) == -1 ? -1 : 1);
            s.target_left_mps = cmd.left_v / tuning::motor_rail_volts;   // commanded duty (open loop)
            s.target_right_mps = cmd.right_v / tuning::motor_rail_volts;
            s.exec_us = static_cast<uint32_t>(s_clock.now_us() - now_us);
            s.period_us = static_cast<uint32_t>(period_us);
            s.mode = static_cast<uint8_t>(cmd.ph);
            s.flags = static_cast<uint8_t>((out.dir_pending_left ? 1u : 0u) | (out.dir_pending_right ? 2u : 0u) |
                                           (out.dir_timeout_fault ? 4u : 0u) | (sink > 1e30f ? 8u : 0u));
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
    uint32_t sonar_seen_seq[k_sonars]{};
    uint64_t sonar_last_ts[k_sonars]{};
    uint32_t sonar_step_max_us = 0u;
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

        // Task buttons at 50 Hz, as the ui driver will; only the I2C load matters here.
        if (now_us - last_btn_us >= timing::btn_poll_period_us) {
            last_btn_us = now_us;
            uint8_t gpiob = 0xFFu;
            if (s_i2c.read_reg(pins::mcp23017_addr, k_mcp_gpiob_reg, &gpiob, 1u)) {
                const uint8_t buttons = gpiob & (pins::mcp_btn_task1_bit | pins::mcp_btn_task2_bit);
                if (buttons != last_buttons) {
                    if (last_buttons != 0xFFu) (void)s_ch_io.push_text(now_us, "task button changed");
                    last_buttons = buttons;
                }
            }
        }

        // Sonars: the driver starts a new 20 ms slot when one is due (trigger = expander writes) and
        // collects the previous echo, which the MCPWM capture hardware timed.
        const uint64_t s0 = s_clock.now_us();
        s_sonars.step(now_us);
        const uint32_t step_us = static_cast<uint32_t>(s_clock.now_us() - s0);
        if (step_us > sonar_step_max_us) sonar_step_max_us = step_us;
        for (uint8_t id = 0u; id < k_sonars; ++id) {
            const core::sonar_sample smp = s_sonars.latest(id);
            if (smp.seq == sonar_seen_seq[id]) continue;
            sonar_seen_seq[id] = smp.seq;
            core::telem_sonar_sample rec{};
            rec.sensor_id = id;
            rec.status = static_cast<uint8_t>(smp.status);
            rec.no_echo = smp.no_echo ? 1u : 0u;
            rec.stuck = smp.stuck ? 1u : 0u;
            rec.range_m = smp.range_m;
            rec.seq = smp.seq;
            rec.interval_us = (sonar_last_ts[id] > 0ull && smp.timestamp_us > sonar_last_ts[id])
                                  ? static_cast<uint32_t>(smp.timestamp_us - sonar_last_ts[id])
                                  : 0u;
            rec.age_us = (now_us > smp.timestamp_us) ? static_cast<uint32_t>(now_us - smp.timestamp_us) : 0u;
            rec.step_max_us = sonar_step_max_us;
            const drivers::sonar_array_driver::ping_debug dbg = s_sonars.debug_info(id);
            rec.rise_delay_us = dbg.rise_delay_us;
            rec.ping_gap_us = dbg.ping_gap_us;
            sonar_last_ts[id] = smp.timestamp_us;
            sonar_step_max_us = 0u;
            (void)s_ch_io.push(now_us, core::telem_record_type::sonar_sample, &rec, sizeof(rec));
        }

        s_expander.step(now_us);

        win.record(period_us, k_io_wait_ms * 1000ull, k_io_late_us, s_clock.now_us() - now_us, true);
        if (win.due(now_us)) {
            push_health(s_ch_io, now_us, s_expander.health());
            for (uint8_t id = 0u; id < k_sonars; ++id) {
                push_health(s_ch_io, now_us, s_sonars.health(id));
            }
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
        case core::device_id::dev_sonar_f: return "sonar F";
        case core::device_id::dev_sonar_fl: return "sonar FL";
        case core::device_id::dev_sonar_fr: return "sonar FR";
        case core::device_id::dev_sonar_l: return "sonar L";
        case core::device_id::dev_sonar_r: return "sonar R";
        default: return "device";
    }
}

// TELEM-only tally of sonar results, printed once a second (the per-ping records go over WiFi).
struct sonar_tally {
    float last_m = 0.0f;
    uint32_t results = 0u;
    uint32_t no_echo = 0u;
    uint32_t stuck = 0u;
    uint32_t no_resp = 0u;
    uint32_t max_interval_us = 0u;
    uint32_t step_max_us = 0u;
    uint32_t max_rise_us = 0u;
    uint32_t min_gap_us = 0u;  // 0 = none seen yet
};
sonar_tally s_sonar_tally[k_sonars];

void print_sonar_summary() {
    static constexpr const char* k_names[k_sonars] = {"F", "FL", "FR", "L", "R"};
    uint32_t step_max = 0u;
    uint32_t rise_max = 0u;
    uint32_t gap_min = 0u;
    for (const sonar_tally& t : s_sonar_tally) {
        if (t.max_rise_us > rise_max) rise_max = t.max_rise_us;
        if (t.min_gap_us > 0u && (gap_min == 0u || t.min_gap_us < gap_min)) gap_min = t.min_gap_us;
    }
    std::printf("SONAR");
    for (size_t i = 0u; i < k_sonars; ++i) {
        sonar_tally& t = s_sonar_tally[i];
        if (t.results > 0u && t.no_echo == t.results) {
            std::printf("  %-2s  --  ", k_names[i]);
        } else {
            std::printf("  %-2s %4.2fm", k_names[i], t.last_m);
        }
        std::printf(" %" PRIu32 "/s", t.results);
        if (t.no_echo > 0u) std::printf(" noecho %" PRIu32, t.no_echo);
        if (t.stuck > 0u) std::printf(" STUCK %" PRIu32, t.stuck);
        if (t.no_resp > 0u) std::printf(" NORESP %" PRIu32, t.no_resp);
        std::printf(" every<=%" PRIu32 "ms", t.max_interval_us / 1000u);
        if (t.step_max_us > step_max) step_max = t.step_max_us;
        t = sonar_tally{};
    }
    std::printf("  | step max %" PRIu32 " us  rise max %" PRIu32 " us  ping gap min %" PRIu32 ".%01" PRIu32 " ms\n",
                step_max, rise_max, gap_min / 1000u, (gap_min % 1000u) / 100u);
}

// UART copy of the slow records, so the bench is readable with no PC tool too.
void print_record(const core::log_record& rec) {
    switch (static_cast<core::telem_record_type>(rec.record_type)) {
        case core::telem_record_type::loop_stats: {
            core::telem_loop_stats st{};
            std::memcpy(&st, rec.payload, sizeof(st));
            std::printf("%-5s exec max %4" PRIu32 " us  jitter max %5" PRIu32 " us  late %" PRIu32 "  dropped %" PRIu32
                        "  stack free %" PRIu32,
                        source_name(rec.source_id), st.max_exec_us, st.max_jitter_us, st.late_count, st.ring_dropped,
                        st.stack_free_bytes);
            if (rec.source_id == static_cast<uint8_t>(core::task_id::task_telem)) {
                std::printf("  | wifi %s rssi %" PRId32 " dBm  frames %" PRIu32 "  send fail %" PRIu32,
                            !s_link_ok ? "not built in"
                                       : (s_link.peer_ready() ? "PC connected" : (s_link.has_ip() ? "waiting for PC" : "joining")),
                            st.rssi_dbm, st.frames_sent, st.send_fail);
            }
            std::printf("\n");
            if (rec.source_id == static_cast<uint8_t>(core::task_id::task_telem)) {
                print_sonar_summary();
            }
            break;
        }
        case core::telem_record_type::sonar_sample: {
            core::telem_sonar_sample smp{};
            std::memcpy(&smp, rec.payload, sizeof(smp));
            if (smp.sensor_id < k_sonars) {
                sonar_tally& t = s_sonar_tally[smp.sensor_id];
                ++t.results;
                if (smp.no_echo) {
                    ++t.no_echo;
                } else {
                    t.last_m = smp.range_m;
                }
                if (smp.stuck) ++t.stuck;
                if (smp.status == static_cast<uint8_t>(core::sample_status::error)) ++t.no_resp;
                if (smp.interval_us > t.max_interval_us) t.max_interval_us = smp.interval_us;
                if (smp.step_max_us > t.step_max_us) t.step_max_us = smp.step_max_us;
                if (smp.rise_delay_us > t.max_rise_us) t.max_rise_us = smp.rise_delay_us;
                if (smp.ping_gap_us > 0u && (t.min_gap_us == 0u || smp.ping_gap_us < t.min_gap_us)) {
                    t.min_gap_us = smp.ping_gap_us;
                }
            }
            break;
        }
        case core::telem_record_type::device_health: {
            core::telem_device_health h{};
            std::memcpy(&h, rec.payload, sizeof(h));
            if (h.state != 0u || h.error_count != 0u) {  // only shout when something is wrong
                std::printf("  %s %s errors %" PRIu32 " drops %" PRIu32 "\n", device_name(h.dev_id),
                            h.state == 1u ? "DEGRADED" : "FAILED", h.error_count, h.drop_count);
            }
            break;
        }
        case core::telem_record_type::dir_event: {
            core::telem_dir_event ev{};
            std::memcpy(&ev, rec.payload, sizeof(ev));
            std::printf("  dir #%" PRIu32 " L%+d R%+d %s  request->applied %" PRIu32 " us (i2c %" PRIu32 " us)\n",
                        ev.req_id, ev.left_dir, ev.right_dir, ev.ok ? "ok" : "FAILED", ev.latency_us, ev.i2c_write_us);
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
                if (rec.record_type != static_cast<uint8_t>(core::telem_record_type::ctrl_snapshot)) {
                    print_record(rec);
                }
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

        win.record(period_us, timing::telem_frame_period_us, timing::telem_frame_period_us * 2ull,
                   s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            const hal::udp_link_stats ls = s_link.stats();
            core::telem_loop_stats st{};
            st.max_exec_us = win.max_exec_us;
            st.max_jitter_us = win.max_jitter_us;
            st.late_count = win.late;
            st.ring_dropped = s_ch_telem.dropped();
            st.stack_free_bytes = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
            st.rssi_dbm = ls.rssi_dbm;
            st.frames_sent = ls.frames_sent;
            st.send_fail = ls.send_fail;
            (void)s_ch_telem.push(now_us, core::telem_record_type::loop_stats, &st, sizeof(st));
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

    // Echo pins in sonar id order (geometry::sonar_poses): F, FL, FR, L, R.
    static constexpr int k_echo_gpio[k_sonars] = {pins::sonar_echo_front_gpio, pins::sonar_echo_fl_gpio,
                                                  pins::sonar_echo_fr_gpio, pins::sonar_echo_left_gpio,
                                                  pins::sonar_echo_right_gpio};
    bool echo_ok = true;
    perabot::hal::edge_timer* echo_ptrs[k_sonars]{};
    for (size_t i = 0u; i < k_sonars; ++i) {
        echo_ok = s_echo[i].init_capture(static_cast<int>(i), k_echo_gpio[i], true) && echo_ok;
        echo_ptrs[i] = &s_echo[i];
    }
    // Driver default schedule = Trial 1 order F, L, R, F, FL, FR, >= 49 ms between any two pings.
    const bool sonar_ok = exp_ok && echo_ok && s_sonars.init(&s_expander, echo_ptrs, nullptr);
    ESP_LOGI(k_tag, "sonar: max %.2f m, ping gap >= %u us, echo capture timer %u Hz",
             static_cast<double>(tuning::sonar_max_range_m), static_cast<unsigned>(timing::sonar_ping_gap_min_us),
             static_cast<unsigned>(s_echo[0].resolution_hz()));

    const bool motors_ok = pwm_ok && s_motors.init(&s_pwm_left, &s_pwm_right, &s_dir_req, &s_dir_applied);
    const bool enc_ok = pcnt_ok && s_encoders.init(&s_pcnt_left, &s_pcnt_right, nullptr);
    if (motors_ok) {
        s_motors.set_rail_voltage(tuning::motor_rail_volts);
        s_motors.set_slew_limit(tuning::motor_slew_volts_per_s / tuning::motor_rail_volts);
    }

    ESP_LOGI(k_tag, "init: abort=%d i2c=%d expander=%d pwm=%d pcnt=%d motors=%d encoders=%d sonar=%d", abort_ok,
             i2c_ok, exp_ok, pwm_ok, pcnt_ok, motors_ok, enc_ok, sonar_ok);
    return abort_ok && exp_ok && motors_ok && enc_ok && sonar_ok;
}

}  // namespace

extern "C" void app_main(void) {
    s_dir_req.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_dir_applied.set_critical_hooks(crit_enter, crit_exit, &s_mux);

    vTaskDelay(pdMS_TO_TICKS(300));
    if (!init_hardware()) {
        s_motors.safe();
        s_sonars.safe();
        s_expander.safe();
        ESP_LOGE(k_tag, "init failed: nothing will move. Check wiring and the line above.");
        return;
    }

    s_link_ok = s_link.init(k_ssid, k_password, tuning::telem_udp_port);
    if (s_link_ok) {
        ESP_LOGI(k_tag, "DEBUG build: WiFi telemetry on. Run: python tools/telem_rx.py");
    } else {
#if defined(CONFIG_PERABOT_TELEM_WIFI)
        ESP_LOGE(k_tag, "WiFi init failed (empty SSID in sdkconfig.wifi?). UART only.");
#else
        ESP_LOGI(k_tag, "competition build: radio not built in. UART only (baseline for comparison).");
#endif
    }
    ESP_LOGI(k_tag, "Trial 1 IO bench step 1: motion starts in 5 s. WHEELS OFF THE GROUND. ABORT (GPIO0) stops.");

    // SENSOR_IO first so its handle exists before CTRL can notify it.
    (void)xTaskCreatePinnedToCore(sensor_io_task, "SENSOR_IO", timing::stack_bytes_sensor_io, nullptr,
                                  timing::prio_sensor_io, &s_sensor_io_handle, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(telem_task, "TELEM", timing::stack_bytes_telem, nullptr, timing::prio_telem,
                                  nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(ctrl_task, "CTRL", timing::stack_bytes_ctrl, nullptr, timing::prio_ctrl, nullptr,
                                  timing::core_ctrl);
}
