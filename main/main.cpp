// L2 Trial 1 real-time bench, step 3: every Trial 1 task at its Trial 1 rate and priority, real sensors, fake
// control/perception/mission work. Measures whether any task runs late and how old its input data is.
// Run it twice: competition build (no radio) and debug build (WiFi telemetry), and compare.
// WHEELS OFF THE GROUND. ABORT (GPIO0) stops the motors.
//
// core 1  CTRL      prio 20, 5 ms   real encoders + motors (dir handshake via SENSOR_IO), reads IMU and obstacle
//                                    mailboxes, FAKE estimator/pursuit/PI (busy k_ctrl_work_us)
// core 0  SENSOR_IO prio 20, 5 ms   sole I2C owner: dir handshake, STBY, 5 sonars (~50 ms apart), buttons, expander
//         IMU       prio 19, 5 ms   real BNO085 RVC on UART2 -> mailbox
//         LIDAR     prio 18, 5 ms   real LDS on UART1 + rpm PI -> sectors in a triple buffer
//         PERCEPT   prio 10, 20 ms  takes each new sector: FAKE occupancy (busy) -> obstacle summary mailbox;
//                                    FAKE A* (busy) every 200 ms
//         MISSION   prio 8,  50 ms  FAKE (busy), reads the obstacle summary
//         TELEM     prio 2,  20 ms  WiFi frames to tools/telem_rx.py (debug build); UART: timing table every 5 s
//                                    when no PC is connected, else a one-line verdict. First 10 s not counted.
// The fake loads are deliberately on the heavy side; tune the k_*_work_us constants as real code lands.

#include <atomic>
#include <cinttypes>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_memory_utils.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "capture.h"
#include "clock.h"
#include "encoders.h"
#include "expander.h"
#include "geometry.h"
#include "i2c.h"
#include "imu.h"
#include "lidar.h"
#include "mailbox.h"
#include "motors.h"
#include "pcnt.h"
#include "pins.h"
#include "pwm.h"
#include "sonar.h"
#include "telem.h"
#include "timing.h"
#include "triple_buffer.h"
#include "tuning.h"
#include "types.h"
#include "uart.h"
#include "udp_link.h"

namespace {

namespace pins = perabot::config::pins;
namespace geometry = perabot::config::geometry;
namespace timing = perabot::config::timing;
namespace tuning = perabot::config::tuning;
namespace core = perabot::core;
namespace hal = perabot::hal;
namespace drivers = perabot::drivers;

constexpr const char* k_tag = "l2_t1_rt";
constexpr size_t k_sonars = geometry::sonar_count;

// Task periods (ms) and "late" thresholds (wake-to-wake period above this counts as late).
constexpr uint32_t k_ctrl_period_ms = 5u;
constexpr uint32_t k_io_wait_ms = 5u;       // SENSOR_IO also wakes on CTRL's notify
constexpr uint32_t k_imu_period_ms = 5u;    // RVC sends every 10 ms; polling at 5 ms keeps timestamps tight
constexpr uint32_t k_lidar_period_ms = 5u;
constexpr uint32_t k_percept_period_ms = 20u;
constexpr uint32_t k_mission_period_ms = 50u;
// CTRL: arch jitter target (timing::ctrl_jitter_target_us = 100 us) is the limit now that a GPTimer wakes it.
constexpr uint64_t k_ctrl_late_us = timing::ctrl_period_us + timing::ctrl_jitter_target_us;
constexpr uint64_t k_io_late_us = 10000ull;
constexpr uint64_t k_imu_late_us = 10000ull;
constexpr uint64_t k_lidar_late_us = 10000ull;
constexpr uint64_t k_percept_late_us = 40000ull;
constexpr uint64_t k_mission_late_us = 100000ull;

// Fake work (busy loops standing in for code that is not written yet).
constexpr uint64_t k_ctrl_work_us = 400ull;            // estimator + pursuit + PI + governor
constexpr uint64_t k_percept_sector_work_us = 3000ull;  // deskew + occupancy update per sector
constexpr uint64_t k_percept_plan_work_us = 15000ull;   // bounded A* replan
constexpr uint64_t k_percept_plan_period_us = 200000ull;
constexpr uint64_t k_mission_work_us = 200ull;

constexpr uint32_t k_glitch_filter_ns = 1000u;
constexpr uint8_t k_mcp_gpiob_reg = 0x13u;         // MCP23017 GPIOB: task buttons B0/B1
constexpr uint64_t k_start_delay_us = 5000000ull;  // STBY low, nothing moves for the first 5 s
constexpr size_t k_imu_uart_rx_bytes = 1024u;
constexpr size_t k_lidar_uart_rx_bytes = 2048u;
constexpr uint32_t k_report_every_windows = 5u;   // UART table / verdict every 5 s
constexpr size_t k_bench_telem_stack_bytes = 6144u;
constexpr uint64_t k_warmup_us = 10000000ull;     // boot, sensor start-up, WiFi join: not counted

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
hal::EspUartSource s_imu_uart;
drivers::imu_driver s_imu;
hal::EspUartSource s_lidar_uart;
hal::EspPwmOutput s_lidar_pwm;
drivers::lidar_driver s_lidar;

core::mailbox<core::dir_request> s_dir_req;
core::mailbox<core::dir_applied> s_dir_applied;
core::mailbox<core::imu_sample> s_imu_mbox;
core::mailbox<core::obstacle_summary> s_obs_mbox;
core::triple_buffer<core::lidar_sector> s_sectors;
std::atomic<bool> s_stby_want{false};
TaskHandle_t s_sensor_io_handle = nullptr;
TaskHandle_t s_task_handles[8]{};  // by core::task_id, for the CPU table

// ---- CTRL wake-up: a GPTimer alarm on core 1 (arch), not the FreeRTOS tick. On the S3 only core 0 advances
// the tick count, so with tick-based delays anything that holds off core 0's tick (WiFi, flash, critical
// sections) also delays CTRL on core 1. The alarm ISR is allocated on core 1 because CTRL installs it.
gptimer_handle_t s_ctrl_timer = nullptr;
TaskHandle_t s_ctrl_handle = nullptr;
volatile uint64_t s_ctrl_alarm_us = 0ull;  // ISR -> CTRL, same core; next write is 5 ms later
std::atomic<uint32_t> s_ctrl_wake_max_us{0u};
std::atomic<uint32_t> s_ctrl_isr_late_max_us{0u};  // alarm-to-alarm interval over 5 ms: the ISR itself ran late
std::atomic<uint32_t> s_ctrl_overruns{0u};
std::atomic<uint32_t> s_ctrl_timer_misses{0u};

bool IRAM_ATTR ctrl_alarm_isr(gptimer_handle_t, const gptimer_alarm_event_data_t*, void*) {
    s_ctrl_alarm_us = static_cast<uint64_t>(esp_timer_get_time());
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_ctrl_handle, &woken);
    return woken == pdTRUE;
}

// Call from CTRL itself (core 1). 1 MHz count, alarm every ctrl_period_us, auto-reload.
bool start_ctrl_timer() {
    gptimer_config_t cfg{};
    cfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    cfg.direction = GPTIMER_COUNT_UP;
    cfg.resolution_hz = 1000000u;
    if (gptimer_new_timer(&cfg, &s_ctrl_timer) != ESP_OK) return false;
    gptimer_event_callbacks_t cbs{};
    cbs.on_alarm = ctrl_alarm_isr;
    gptimer_alarm_config_t alarm{};
    alarm.alarm_count = timing::ctrl_period_us;
    alarm.reload_count = 0u;
    alarm.flags.auto_reload_on_alarm = true;
    return gptimer_register_event_callbacks(s_ctrl_timer, &cbs, nullptr) == ESP_OK &&
           gptimer_set_alarm_action(s_ctrl_timer, &alarm) == ESP_OK && gptimer_enable(s_ctrl_timer) == ESP_OK &&
           gptimer_start(s_ctrl_timer) == ESP_OK;
}

core::telem_channel s_ch_ctrl{core::task_id::task_ctrl};
core::telem_channel s_ch_io{core::task_id::task_sensor_io};
core::telem_channel s_ch_imu{core::task_id::task_imu};
core::telem_channel s_ch_lidar{core::task_id::task_lidar};
core::telem_channel s_ch_percept{core::task_id::task_percept};
core::telem_channel s_ch_mission{core::task_id::task_mission};
core::telem_channel s_ch_telem{core::task_id::task_telem};
core::telem_channel* const s_channels[] = {&s_ch_ctrl,    &s_ch_io,      &s_ch_imu,  &s_ch_lidar,
                                           &s_ch_percept, &s_ch_mission, &s_ch_telem};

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

uint32_t clamp_u32(uint64_t v) { return (v > 0xFFFFFFFFull) ? 0xFFFFFFFFu : static_cast<uint32_t>(v); }
uint64_t age_of(uint64_t now_us, uint64_t ts_us) { return (ts_us > 0ull && now_us > ts_us) ? now_us - ts_us : 0ull; }

// Per-task loop health over one stats window; owned by that task only.
// late_only: for event-driven loops (SENSOR_IO) an early wake is normal, so only lateness counts as jitter.
struct loop_window {
    uint32_t max_exec_us = 0u;
    uint32_t max_jitter_us = 0u;
    uint32_t max_period_us = 0u;
    uint32_t late = 0u;
    uint32_t items = 0u;
    uint32_t max_age_us = 0u;
    uint32_t extra = 0u;
    uint64_t window_start_us = 0ull;

    void record(uint64_t period_us, uint64_t nominal_us, uint64_t late_us, uint64_t exec_us, bool late_only = false) {
        uint64_t jitter = 0ull;
        if (period_us > nominal_us) {
            jitter = period_us - nominal_us;
        } else if (!late_only) {
            jitter = nominal_us - period_us;
        }
        if (exec_us > max_exec_us) max_exec_us = clamp_u32(exec_us);
        if (jitter > max_jitter_us) max_jitter_us = clamp_u32(jitter);
        if (period_us > max_period_us) max_period_us = clamp_u32(period_us);
        if (period_us > late_us) ++late;
    }
    void note_age(uint64_t age_us) {
        if (age_us > max_age_us) max_age_us = clamp_u32(age_us);
    }
    void note_extra_max(uint64_t v) {
        if (v > extra) extra = clamp_u32(v);
    }

    bool due(uint64_t now_us) const { return now_us - window_start_us >= timing::telem_stats_period_us; }

    core::telem_loop_stats stats(const core::telem_channel& ch) const {
        core::telem_loop_stats st{};
        st.max_exec_us = max_exec_us;
        st.max_jitter_us = max_jitter_us;
        st.late_count = late;
        st.ring_dropped = ch.dropped();
        st.stack_free_bytes = static_cast<uint32_t>(uxTaskGetStackHighWaterMark(nullptr));
        st.max_period_us = max_period_us;
        st.items = items;
        st.max_age_us = max_age_us;
        st.extra = extra;
        return st;
    }

    void publish(uint64_t now_us, core::telem_channel& ch) {
        const core::telem_loop_stats st = stats(ch);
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
    h.last_sample_age_us = clamp_u32(age_of(now_us, rep.last_sample_us));
    (void)ch.push(now_us, core::telem_record_type::device_health, &h, sizeof(h));
}

// ---------------------------------------------------------------- CTRL (core 1)
void ctrl_task(void*) {
    s_ctrl_handle = xTaskGetCurrentTaskHandle();
    const bool use_timer = start_ctrl_timer();
    TickType_t wake = xTaskGetTickCount();  // only for the fallback if the GPTimer could not start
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

    uint64_t prev_alarm_us = 0ull;
    if (!use_timer) (void)s_ch_ctrl.push_text(s_clock.now_us(), "GPTimer FAILED: CTRL on tick delays");

    for (;;) {
        if (use_timer) {
            // Fallback timeout 4 periods: only if the alarm stopped. More than 1 pending = CTRL overran a period.
            const uint32_t pending = ulTaskNotifyTake(pdTRUE, ticks_at_least_one(4u * k_ctrl_period_ms));
            if (pending == 0u) {
                s_ctrl_timer_misses.fetch_add(1u);
            } else {
                const uint64_t alarm_us = s_ctrl_alarm_us;
                const uint32_t lat = clamp_u32(age_of(s_clock.now_us(), alarm_us));
                if (lat > s_ctrl_wake_max_us.load()) s_ctrl_wake_max_us.store(lat);
                if (pending > 1u) {
                    s_ctrl_overruns.fetch_add(pending - 1u);
                } else if (prev_alarm_us != 0ull && alarm_us - prev_alarm_us > timing::ctrl_period_us) {
                    // The hardware alarm is exact, so a longer gap between two ISR entries = interrupts were
                    // held off on core 1 (critical section / kernel lock), not a scheduling delay.
                    const uint32_t late = clamp_u32(alarm_us - prev_alarm_us - timing::ctrl_period_us);
                    if (late > s_ctrl_isr_late_max_us.load()) s_ctrl_isr_late_max_us.store(late);
                }
                prev_alarm_us = alarm_us;
            }
        } else {
            (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_ctrl_period_ms));
        }
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;
        const float dt_s = static_cast<float>(period_us) * 1e-6f;
        ++win.items;

        const core::wheel_sample ws = s_encoders.step(now_us);

        // Inputs the real estimator/governor will use: how old are they when CTRL reads them?
        core::imu_sample imu{};
        if (s_imu_mbox.read(imu)) win.note_age(age_of(now_us, imu.timestamp_us));
        core::obstacle_summary obs{};
        if (s_obs_mbox.read(obs)) win.note_extra_max(age_of(now_us, obs.timestamp_us));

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

        sink = busy_work(s_clock.now_us() + k_ctrl_work_us, sink);  // FAKE estimator/pursuit/PI/governor

        if (++tick % tuning::telem_ctrl_decimation == 0u) {
            core::telem_ctrl_snapshot s{};
            s.meas_left_mps = ws.left_speed_mps;
            s.meas_right_mps = ws.right_speed_mps;
            s.duty_left = s_motors.last_left_duty() * static_cast<float>(static_cast<int8_t>(s_motors.applied_left_dir()) == -1 ? -1 : 1);
            s.duty_right = s_motors.last_right_duty() * static_cast<float>(static_cast<int8_t>(s_motors.applied_right_dir()) == -1 ? -1 : 1);
            s.target_left_mps = cmd.left_v / tuning::motor_rail_volts;   // commanded duty (open loop)
            s.target_right_mps = cmd.right_v / tuning::motor_rail_volts;
            s.yaw_rad = imu.yaw_rad;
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

        const uint64_t s0 = s_clock.now_us();
        s_sonars.step(now_us);
        const uint32_t step_us = static_cast<uint32_t>(s_clock.now_us() - s0);
        if (step_us > sonar_step_max_us) sonar_step_max_us = step_us;
        win.note_extra_max(step_us);
        for (uint8_t id = 0u; id < k_sonars; ++id) {
            const core::sonar_sample smp = s_sonars.latest(id);
            if (smp.seq == sonar_seen_seq[id]) continue;
            sonar_seen_seq[id] = smp.seq;
            ++win.items;
            win.note_age(age_of(now_us, smp.timestamp_us));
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
            rec.age_us = clamp_u32(age_of(now_us, smp.timestamp_us));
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

// ---------------------------------------------------------------- IMU (core 0)
void imu_task(void*) {
    // UART initialised here so its interrupt is allocated on core 0.
    const bool ok = s_imu_uart.init(pins::imu_uart_port, pins::imu_uart_rx_gpio, pins::imu_uart_tx_gpio,
                                    static_cast<int>(pins::imu_uart_baud), k_imu_uart_rx_bytes, true) &&
                    s_imu.init(&s_imu_uart, &s_imu_mbox);
    if (!ok) {
        (void)s_ch_imu.push_text(s_clock.now_us(), "IMU init FAILED: task stopped");
        vTaskDelete(nullptr);
        return;
    }
    s_imu.set_calibration(0.0f, 0.0f, 1.0f);
    s_imu_uart.flush();

    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    uint32_t last_seq = 0u;
    uint64_t last_ts = 0ull;
    loop_window win{};
    win.window_start_us = prev_us;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_imu_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        s_imu.step(now_us);
        const core::imu_sample smp = s_imu.latest();
        if (smp.seq != last_seq) {
            last_seq = smp.seq;
            ++win.items;
            win.note_age(age_of(now_us, smp.timestamp_us));
            if (last_ts > 0ull && smp.timestamp_us > last_ts) win.note_extra_max(smp.timestamp_us - last_ts);
            last_ts = smp.timestamp_us;
        }

        win.record(period_us, k_imu_period_ms * 1000ull, k_imu_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            push_health(s_ch_imu, now_us, s_imu.health());
            win.publish(now_us, s_ch_imu);
        }
    }
}

// ---------------------------------------------------------------- LIDAR (core 0)
void lidar_task(void*) {
    const bool ok = s_lidar_pwm.init(pins::ledc_ch_lidar_motor, pins::lidar_motor_pwm_gpio,
                                     pins::lidar_motor_pwm_freq_hz, pins::pwm_resolution_bits, false) &&
                    s_lidar_uart.init(pins::lidar_uart_port, pins::lidar_uart_rx_gpio, pins::lidar_uart_tx_gpio,
                                      static_cast<int>(pins::lidar_uart_baud), k_lidar_uart_rx_bytes, true) &&
                    s_lidar.init(&s_lidar_uart, &s_lidar_pwm, &s_sectors, nullptr);
    if (!ok) {
        s_lidar_pwm.force_low_immediate();
        (void)s_ch_lidar.push_text(s_clock.now_us(), "LIDAR init FAILED: task stopped");
        vTaskDelete(nullptr);
        return;
    }
    s_lidar.set_angle_calib(geometry::lidar_pose.yaw_rad, geometry::lidar_direction_sign);
    s_lidar_uart.flush();

    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    uint64_t last_sector_end_us = 0ull;
    loop_window win{};
    win.window_start_us = prev_us;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_lidar_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        s_lidar.step(now_us);
        const uint64_t end_us = s_lidar.latest().end_time_us;
        if (end_us != last_sector_end_us) {
            last_sector_end_us = end_us;
            ++win.items;
        }

        win.record(period_us, k_lidar_period_ms * 1000ull, k_lidar_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            win.extra = static_cast<uint32_t>(std::lround(s_lidar.current_rpm() * 10.0f));
            push_health(s_ch_lidar, now_us, s_lidar.health());
            win.publish(now_us, s_ch_lidar);
        }
    }
}

// ---------------------------------------------------------------- PERCEPT (core 0)
void percept_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    uint64_t last_plan_us = prev_us;
    uint32_t obs_seq = 0u;
    float sink = 1.0f;
    loop_window win{};
    win.window_start_us = prev_us;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_percept_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        const core::lidar_sector* sec = nullptr;
        if (s_sectors.acquire_read(sec) && sec != nullptr) {
            ++win.items;
            win.note_age(age_of(now_us, sec->end_time_us));
            sink = busy_work(s_clock.now_us() + k_percept_sector_work_us, sink);  // FAKE deskew + occupancy

            core::obstacle_summary obs{};
            obs.timestamp_us = sec->end_time_us;  // the data's age, not when PERCEPT finished
            obs.seq = ++obs_seq;
            obs.status = core::sample_status::ok;
            obs.min_front_range_m = tuning::lidar_max_range_m;
            for (uint16_t i = 0u; i < sec->point_count; ++i) {
                if (sec->range_m[i] > 0.0f && sec->range_m[i] < obs.min_front_range_m) {
                    obs.min_front_range_m = sec->range_m[i];
                }
            }
            s_obs_mbox.write(obs);
        }

        if (now_us - last_plan_us >= k_percept_plan_period_us) {
            last_plan_us = now_us;
            ++win.extra;
            sink = busy_work(s_clock.now_us() + k_percept_plan_work_us, sink);  // FAKE bounded A*
        }

        win.record(period_us, k_percept_period_ms * 1000ull, k_percept_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            if (sink > 1e30f) (void)s_ch_percept.push_text(now_us, "sink");  // keeps the busy work alive
            win.publish(now_us, s_ch_percept);
        }
    }
}

// ---------------------------------------------------------------- MISSION (core 0)
void mission_task(void*) {
    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    float sink = 1.0f;
    loop_window win{};
    win.window_start_us = prev_us;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_mission_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;
        ++win.items;

        core::obstacle_summary obs{};
        if (s_obs_mbox.read(obs)) win.note_age(age_of(now_us, obs.timestamp_us));
        sink = busy_work(s_clock.now_us() + k_mission_work_us, sink);  // FAKE mission state machine

        win.record(period_us, k_mission_period_ms * 1000ull, k_mission_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            if (sink > 1e30f) (void)s_ch_mission.push_text(now_us, "sink");
            win.publish(now_us, s_ch_mission);
        }
    }
}

// ---------------------------------------------------------------- TELEM (core 0)
const char* source_name(uint8_t id) {
    switch (static_cast<core::task_id>(id)) {
        case core::task_id::task_ctrl: return "CTRL";
        case core::task_id::task_supervisor: return "SUPER";
        case core::task_id::task_sensor_io: return "IO";
        case core::task_id::task_imu: return "IMU";
        case core::task_id::task_lidar: return "LIDAR";
        case core::task_id::task_percept: return "PERCEPT";
        case core::task_id::task_mission: return "MISSION";
        case core::task_id::task_telem: return "TELEM";
        default: return "?";
    }
}

const char* device_name(uint8_t id) {
    switch (static_cast<core::device_id>(id)) {
        case core::device_id::dev_lidar: return "lidar";
        case core::device_id::dev_imu: return "imu";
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

// ---- schedule (what each task was designed for) and the pass/fail table ----
// A task is BAD if, after the warm-up, its wake-to-wake period ever went over its limit.
struct task_sched {
    core::task_id id;
    const char* name;
    int core_id;
    uint32_t prio;
    uint32_t design_us;
    uint32_t limit_us;
};
constexpr task_sched k_sched[] = {
    {core::task_id::task_ctrl, "CTRL", timing::core_ctrl, timing::prio_ctrl, k_ctrl_period_ms * 1000u,
     static_cast<uint32_t>(k_ctrl_late_us)},
    {core::task_id::task_sensor_io, "IO", timing::core_io_and_mission, timing::prio_sensor_io, k_io_wait_ms * 1000u,
     static_cast<uint32_t>(k_io_late_us)},
    {core::task_id::task_imu, "IMU", timing::core_io_and_mission, timing::prio_imu, k_imu_period_ms * 1000u,
     static_cast<uint32_t>(k_imu_late_us)},
    {core::task_id::task_lidar, "LIDAR", timing::core_io_and_mission, timing::prio_lidar, k_lidar_period_ms * 1000u,
     static_cast<uint32_t>(k_lidar_late_us)},
    {core::task_id::task_percept, "PERCEPT", timing::core_io_and_mission, timing::prio_percept,
     k_percept_period_ms * 1000u, static_cast<uint32_t>(k_percept_late_us)},
    {core::task_id::task_mission, "MISSION", timing::core_io_and_mission, timing::prio_mission,
     k_mission_period_ms * 1000u, static_cast<uint32_t>(k_mission_late_us)},
    {core::task_id::task_telem, "TELEM", timing::core_io_and_mission, timing::prio_telem,
     static_cast<uint32_t>(timing::telem_frame_period_us), static_cast<uint32_t>(timing::telem_frame_period_us * 2u)},
};

constexpr const char* k_red = "\033[1;31m";
constexpr const char* k_green = "\033[32m";
constexpr const char* k_reset = "\033[0m";

// Worst values after the warm-up, per task, kept by TELEM from the loop_stats records it forwards.
struct since_start {
    bool seen = false;
    uint32_t max_exec_us = 0u;
    uint32_t max_period_us = 0u;
    uint32_t max_age_us = 0u;
    uint32_t max_extra = 0u;
    uint32_t late_total = 0u;
    uint32_t last_items = 0u;
    uint32_t last_extra = 0u;
    uint32_t last_period_us = 0u;  // worst period in the latest window ("NOW")
    uint32_t min_stack = 0xFFFFFFFFu;
};
since_start s_since[8];
core::telem_cpu_stats s_cpu_last{};
bool s_cpu_valid = false;
uint32_t s_cpu_min_idle_permille[2] = {1000u, 1000u};
uint32_t s_ctrl_wake_worst_us = 0u;  // after warm-up
uint32_t s_ctrl_isr_worst_us = 0u;
uint8_t s_dev_state[16]{};   // latest health state by device_id
float s_sonar_last_m[k_sonars]{};
bool s_sonar_echo[k_sonars]{};

bool task_bad(const task_sched& t) {
    const since_start& s = s_since[static_cast<uint8_t>(t.id)];
    return s.seen && (s.late_total > 0u || s.max_period_us > t.limit_us);
}

void print_ms(uint32_t us) { std::printf("%6.1f ms", static_cast<double>(us) / 1000.0); }

// Data age limits from timing.h: how old an input may be when the task that uses it reads it.
bool ages_bad() {
    const since_start& c = s_since[static_cast<uint8_t>(core::task_id::task_ctrl)];
    return c.max_age_us > timing::stale_imu_us || c.max_extra > timing::stale_obstacle_summary_us;
}

void print_table(uint64_t up_us) {
    std::printf("\n---- TIMING  t=%" PRIu32 " s  (worst since the %u s warm-up) ----\n",
                static_cast<uint32_t>(up_us / 1000000ull), static_cast<unsigned>(k_warmup_us / 1000000ull));
    std::printf("TASK     CORE PRIO   DESIGN       NOW     WORST      LIMIT   LATE     EXEC    CPU  STATUS\n");
    for (const task_sched& t : k_sched) {
        const uint8_t id = static_cast<uint8_t>(t.id);
        const since_start& s = s_since[id];
        if (!s.seen) {
            std::printf("%-8s  %d   %2" PRIu32 "   (no data yet)\n", t.name, t.core_id, t.prio);
            continue;
        }
        const bool bad = task_bad(t);
        std::printf("%s%-8s  %d   %2" PRIu32 " ", bad ? k_red : "", t.name, t.core_id, t.prio);
        print_ms(t.design_us);
        std::printf(" ");
        print_ms(s.last_period_us);
        std::printf(" ");
        print_ms(s.max_period_us);
        std::printf(" ");
        print_ms(t.limit_us);
        std::printf(" %5" PRIu32 " ", s.late_total);
        print_ms(s.max_exec_us);
        const uint32_t cpu = s_cpu_valid ? s_cpu_last.task_permille[id] : 0u;
        std::printf(" %3" PRIu32 ".%" PRIu32 "%%  %s%s%s\n", cpu / 10u, cpu % 10u, bad ? "" : k_green,
                    bad ? "BAD" : "OK", k_reset);
    }
    if (s_cpu_valid) {
        const bool cpu_bad = s_cpu_min_idle_permille[0] < 200u || s_cpu_min_idle_permille[1] < 200u;
        std::printf("%sCPU idle  core0 %" PRIu32 "%% (min %" PRIu32 "%%)  core1 %" PRIu32 "%% (min %" PRIu32
                    "%%)  %s%s\n",
                    cpu_bad ? k_red : "", static_cast<uint32_t>(s_cpu_last.idle_permille[0]) / 10u,
                    s_cpu_min_idle_permille[0] / 10u, static_cast<uint32_t>(s_cpu_last.idle_permille[1]) / 10u,
                    s_cpu_min_idle_permille[1] / 10u, cpu_bad ? "LOW" : "OK", k_reset);
    }
    if (s_cpu_valid) {
        const bool wake_bad = s_ctrl_wake_worst_us > timing::ctrl_jitter_target_us ||
                              s_ctrl_isr_worst_us > timing::ctrl_jitter_target_us || s_cpu_last.ctrl_overruns != 0u ||
                              s_cpu_last.ctrl_timer_misses != 0u || s_cpu_last.psram_stack_mask != 0u;
        std::printf("%sCTRL WAKE isr late worst %" PRIu32 " us  isr->task now %" PRIu32 " us worst %" PRIu32
                    " us (limit %u)  overruns %" PRIu32 "  misses %" PRIu32 "  psram stacks 0x%x  %s%s\n",
                    wake_bad ? k_red : "", s_ctrl_isr_worst_us, s_cpu_last.ctrl_wake_max_us, s_ctrl_wake_worst_us,
                    static_cast<unsigned>(timing::ctrl_jitter_target_us), s_cpu_last.ctrl_overruns,
                    s_cpu_last.ctrl_timer_misses, static_cast<unsigned>(s_cpu_last.psram_stack_mask),
                    wake_bad ? "BAD" : "OK", k_reset);
    }
    const since_start& c = s_since[static_cast<uint8_t>(core::task_id::task_ctrl)];
    const since_start& io = s_since[static_cast<uint8_t>(core::task_id::task_sensor_io)];
    const bool age_bad = ages_bad();
    std::printf("%sDATA AGE  imu->CTRL %" PRIu32 " ms (limit %u)  lidar->CTRL %" PRIu32 " ms (limit %u)  sonar %"
                PRIu32 " ms  %s%s\n",
                age_bad ? k_red : "", c.max_age_us / 1000u, static_cast<unsigned>(timing::stale_imu_us / 1000u),
                c.max_extra / 1000u, static_cast<unsigned>(timing::stale_obstacle_summary_us / 1000u),
                io.max_age_us / 1000u, age_bad ? "BAD" : "OK", k_reset);

    // Readings, one line: enough to see every sensor is alive.
    const since_start& imu = s_since[static_cast<uint8_t>(core::task_id::task_imu)];
    const since_start& lid = s_since[static_cast<uint8_t>(core::task_id::task_lidar)];
    std::printf("SENSORS   imu %" PRIu32 "/s  lidar %" PRIu32 ".%" PRIu32 " rpm %" PRIu32 " sectors/s  sonar",
                imu.last_items, lid.last_extra / 10u, lid.last_extra % 10u, lid.last_items);
    static constexpr const char* k_names[k_sonars] = {"F", "FL", "FR", "L", "R"};
    for (size_t i = 0u; i < k_sonars; ++i) {
        if (s_sonar_echo[i]) {
            std::printf(" %s %.2f", k_names[i], static_cast<double>(s_sonar_last_m[i]));
        } else {
            std::printf(" %s --", k_names[i]);
        }
    }
    std::printf("\n");
    bool any_dev = false;
    for (uint8_t d = 0u; d < 16u; ++d) {
        if (s_dev_state[d] == 0u) continue;
        if (!any_dev) std::printf("%sDEVICES  ", k_red);
        any_dev = true;
        std::printf(" %s %s", device_name(d), s_dev_state[d] == 1u ? "DEGRADED" : "FAILED");
    }
    if (any_dev) std::printf("%s\n", k_reset);
}

// One line for the WiFi build: the full table is in tools/telem_rx.py.
void print_verdict(uint64_t up_us) {
    std::printf("t=%" PRIu32 " s  ", static_cast<uint32_t>(up_us / 1000000ull));
    bool all_ok = true;
    for (const task_sched& t : k_sched) {
        if (task_bad(t)) {
            if (all_ok) std::printf("%sLATE:", k_red);
            all_ok = false;
            std::printf(" %s", t.name);
        }
    }
    if (all_ok) {
        std::printf("%sall tasks on schedule%s", k_green, k_reset);
    } else {
        std::printf("%s", k_reset);
    }
    std::printf("  (table in telem_rx.py)\n");
}

// Folds each record into the stats above; prints only rare events (text messages).
void note_record(const core::log_record& rec, bool warm) {
    switch (static_cast<core::telem_record_type>(rec.record_type)) {
        case core::telem_record_type::loop_stats: {
            core::telem_loop_stats st{};
            std::memcpy(&st, rec.payload, sizeof(st));
            if (rec.source_id >= 8u) break;
            since_start& s = s_since[rec.source_id];
            s.last_items = st.items;
            s.last_extra = st.extra;
            s.last_period_us = st.max_period_us;
            if (!warm) break;
            s.seen = true;
            if (st.max_exec_us > s.max_exec_us) s.max_exec_us = st.max_exec_us;
            if (st.max_period_us > s.max_period_us) s.max_period_us = st.max_period_us;
            if (st.max_age_us > s.max_age_us) s.max_age_us = st.max_age_us;
            if (st.extra > s.max_extra) s.max_extra = st.extra;
            s.late_total += st.late_count;
            if (st.stack_free_bytes < s.min_stack) s.min_stack = st.stack_free_bytes;
            break;
        }
        case core::telem_record_type::cpu_stats: {
            std::memcpy(&s_cpu_last, rec.payload, sizeof(s_cpu_last));
            s_cpu_valid = true;
            if (!warm) break;
            if (s_cpu_last.ctrl_wake_max_us > s_ctrl_wake_worst_us) s_ctrl_wake_worst_us = s_cpu_last.ctrl_wake_max_us;
            if (s_cpu_last.ctrl_isr_late_max_us > s_ctrl_isr_worst_us) s_ctrl_isr_worst_us = s_cpu_last.ctrl_isr_late_max_us;
            for (int k = 0; k < 2; ++k) {
                if (s_cpu_last.idle_permille[k] < s_cpu_min_idle_permille[k]) {
                    s_cpu_min_idle_permille[k] = s_cpu_last.idle_permille[k];
                }
            }
            break;
        }
        case core::telem_record_type::sonar_sample: {
            core::telem_sonar_sample smp{};
            std::memcpy(&smp, rec.payload, sizeof(smp));
            if (smp.sensor_id < k_sonars) {
                s_sonar_echo[smp.sensor_id] = smp.no_echo == 0u && smp.status == 0u;
                s_sonar_last_m[smp.sensor_id] = smp.range_m;
            }
            break;
        }
        case core::telem_record_type::device_health: {
            core::telem_device_health h{};
            std::memcpy(&h, rec.payload, sizeof(h));
            if (h.dev_id < 16u) s_dev_state[h.dev_id] = h.state;
            break;
        }
        case core::telem_record_type::text:
            std::printf("  [%s] %.48s\n", source_name(rec.source_id), reinterpret_cast<const char*>(rec.payload));
            break;
        default:
            break;
    }
}

// CPU share per task from FreeRTOS run-time stats (1 us counter), over one stats window.
// Read one task at a time with vTaskGetInfo: each call holds the FreeRTOS kernel lock for ~1 us.
// Do NOT use uxTaskGetSystemState here: it holds the kernel lock across every task (~0.1-0.2 ms with the WiFi
// tasks), and core 1's tick interrupt spins on that same lock with interrupts masked, so the CTRL GPTimer
// interrupt waited behind it. That was the occasional 5.1-5.2 ms CTRL period.
uint32_t s_prev_task_rt[8]{};
uint32_t s_prev_idle_rt[2]{};
bool s_cpu_have_prev = false;

uint32_t task_runtime_us(TaskHandle_t h) {
    TaskStatus_t st{};
    vTaskGetInfo(h, &st, pdFALSE, eRunning);  // eRunning: skip the state lookup, no stack scan
    return static_cast<uint32_t>(st.ulRunTimeCounter);
}

bool sample_cpu(uint32_t window_us, core::telem_cpu_stats& out) {
    if (window_us == 0u) return false;
    out = core::telem_cpu_stats{};
    out.window_us = window_us;
    auto to_pm = [window_us](uint32_t us) {
        const uint64_t pm = (static_cast<uint64_t>(us) * 1000ull + window_us / 2u) / window_us;
        return static_cast<uint16_t>(pm > 1000ull ? 1000u : pm);
    };
    uint32_t busy_us[2] = {0u, 0u};  // our tasks, per core
    for (int id = 0; id < 8; ++id) {
        if (s_task_handles[id] == nullptr) continue;
        const uint32_t rt = task_runtime_us(s_task_handles[id]);
        const uint32_t used_us = rt - s_prev_task_rt[id];
        s_prev_task_rt[id] = rt;
        out.task_permille[id] = to_pm(used_us);
        busy_us[(xTaskGetCoreID(s_task_handles[id]) == 1) ? 1 : 0] += used_us;
    }
    for (int c = 0; c < 2; ++c) {
        const uint32_t rt = static_cast<uint32_t>(ulTaskGetIdleRunTimeCounterForCore(c));
        const uint32_t idle_us = rt - s_prev_idle_rt[c];
        s_prev_idle_rt[c] = rt;
        out.idle_permille[c] = to_pm(idle_us);
        // Everything else that ran on this core (WiFi, lwIP, esp_timer, ipc, unpinned tasks) = the rest.
        const uint32_t known_us = idle_us + busy_us[c];
        out.other_permille[c] = to_pm(known_us < window_us ? window_us - known_us : 0u);
    }
    out.ctrl_wake_max_us = s_ctrl_wake_max_us.exchange(0u);
    out.ctrl_isr_late_max_us = s_ctrl_isr_late_max_us.exchange(0u);
    out.ctrl_overruns = s_ctrl_overruns.load();
    out.ctrl_timer_misses = s_ctrl_timer_misses.load();
    for (int id = 0; id < 8; ++id) {
        if (s_task_handles[id] != nullptr && esp_ptr_external_ram(xTaskGetStackStart(s_task_handles[id]))) {
            out.psram_stack_mask = static_cast<uint16_t>(out.psram_stack_mask | (1u << id));
        }
    }
    const bool have_prev = s_cpu_have_prev;
    s_cpu_have_prev = true;
    return have_prev;
}

void telem_task(void*) {
    core::telem_frame_builder frame;
    uint32_t frame_seq = 0u;
    TickType_t wake = xTaskGetTickCount();
    const uint64_t boot_us = s_clock.now_us();
    uint64_t prev_us = boot_us;
    loop_window win{};
    win.window_start_us = prev_us;
    uint32_t windows = 0u;
    core::telem_cpu_stats cpu{};
    (void)sample_cpu(1u, cpu);  // baseline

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
                ++win.items;
                note_record(rec, rec.timestamp_us >= k_warmup_us);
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
            const uint32_t window_us = static_cast<uint32_t>(now_us - win.window_start_us);
            if (sample_cpu(window_us, cpu)) {
                (void)s_ch_telem.push(now_us, core::telem_record_type::cpu_stats, &cpu, sizeof(cpu));
            }
            const hal::udp_link_stats ls = s_link.stats();
            core::telem_loop_stats st = win.stats(s_ch_telem);
            st.rssi_dbm = ls.rssi_dbm;
            st.frames_sent = ls.frames_sent;
            st.send_fail = ls.send_fail;
            (void)s_ch_telem.push(now_us, core::telem_record_type::loop_stats, &st, sizeof(st));
            win = loop_window{};
            win.window_start_us = now_us;
            if (++windows % k_report_every_windows == 0u) {
                if (now_us < k_warmup_us) {
                    std::printf("warming up (%u s)...\n", static_cast<unsigned>(k_warmup_us / 1000000ull));
                } else if (sending) {
                    print_verdict(now_us - boot_us);  // PC has the full table: keep the UART quiet
                } else {
                    print_table(now_us - boot_us);
                }
            }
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

void create_task(TaskFunction_t fn, const char* name, size_t stack, uint32_t prio, int core_id, core::task_id id) {
    TaskHandle_t h = nullptr;
    if (xTaskCreatePinnedToCore(fn, name, stack, nullptr, prio, &h, core_id) != pdPASS) {
        ESP_LOGE(k_tag, "task %s NOT created", name);
        return;
    }
    s_task_handles[static_cast<uint8_t>(id)] = h;
    if (id == core::task_id::task_sensor_io) s_sensor_io_handle = h;
}

}  // namespace

extern "C" void app_main(void) {
    s_dir_req.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_dir_applied.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_imu_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);
    s_obs_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);

    vTaskDelay(pdMS_TO_TICKS(500));  // BNO085 boot (RVC mode) before its UART is opened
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
        ESP_LOGI(k_tag, "competition build: radio not built in. UART only.");
#endif
    }
    ESP_LOGI(k_tag, "Trial 1 real-time bench: all tasks. Fake work: CTRL %u us, PERCEPT %u us/sector + %u us A* "
             "every %u ms, MISSION %u us. Motion starts in 5 s. WHEELS OFF THE GROUND.",
             static_cast<unsigned>(k_ctrl_work_us), static_cast<unsigned>(k_percept_sector_work_us),
             static_cast<unsigned>(k_percept_plan_work_us), static_cast<unsigned>(k_percept_plan_period_us / 1000u),
             static_cast<unsigned>(k_mission_work_us));

    // SENSOR_IO first so its handle exists before CTRL can notify it.
    create_task(sensor_io_task, "SENSOR_IO", timing::stack_bytes_sensor_io, timing::prio_sensor_io,
                timing::core_io_and_mission, core::task_id::task_sensor_io);
    create_task(imu_task, "IMU", timing::stack_bytes_imu, timing::prio_imu, timing::core_io_and_mission,
                core::task_id::task_imu);
    create_task(lidar_task, "LIDAR", timing::stack_bytes_lidar, timing::prio_lidar, timing::core_io_and_mission,
                core::task_id::task_lidar);
    create_task(percept_task, "PERCEPT", timing::stack_bytes_percept, timing::prio_percept,
                timing::core_io_and_mission, core::task_id::task_percept);
    create_task(mission_task, "MISSION", timing::stack_bytes_mission, timing::prio_mission,
                timing::core_io_and_mission, core::task_id::task_mission);
    // Bench TELEM prints tables with printf: more stack than the real TELEM's timing::stack_bytes_telem.
    create_task(telem_task, "TELEM", k_bench_telem_stack_bytes, timing::prio_telem, timing::core_io_and_mission,
                core::task_id::task_telem);
    create_task(ctrl_task, "CTRL", timing::stack_bytes_ctrl, timing::prio_ctrl, timing::core_ctrl,
                core::task_id::task_ctrl);
}
