// L2 step 4c-1: odometry calibration bench. Wheel loops only (step 4b gains), no heading control; the BNO085 IMU
// watches. Measures the effective track width (spins) and the left/right wheel scale (straight + tape measure).
// ROBOT ON THE FLOOR: ~1.2 m straight clear, start line taped on the floor. Touch task button 2 (B7) to start.
// ABORT (GPIO0) stops everything.
//
// Sequence (touch B7):
//   m1 spin CCW 4 turns (by wheel distance: 4 x pi x track per wheel) -> 1.5 s rest
//   m2 spin CW 4 turns -> stop; touch B7 when the robot is back on the start line, facing forward
//   m3 straight 1.0 m forward -> stop; MEASURE the distance travelled with the tape, then touch B7
//   m4 straight 1.0 m back -> stop; measure how far from the start mark it ended (optional)
// Fit: python tools/calib_fit.py --measured-m <your tape reading of m3, in metres>
//
// CTRL (core 1, 5 ms): encoders -> profile -> wheel_pi x2 -> motor_driver -> PWM; one calib record per tick
//   (wheel distances + IMU yaw) and a summary line per move.
// SENSOR_IO (core 0): sole I2C owner: dir_request -> port B -> dir_applied, STBY, touch button 2 on B7.
// IMU (core 0, 5 ms): BNO085 UART-RVC -> mailbox. TELEM (core 0): WiFi to tools/telem_rx.py + UART text.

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
#include "imu.h"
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
#include "uart.h"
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

constexpr const char* k_tag = "l2_odom_calib";
constexpr uint32_t k_ctrl_period_ms = 5u;
constexpr uint32_t k_io_wait_ms = 5u;              // SENSOR_IO also wakes on its own every 5 ms
constexpr uint64_t k_ctrl_late_us = 6000ull;
constexpr uint64_t k_io_late_us = 10000ull;
constexpr uint32_t k_imu_period_ms = 5u;           // RVC sends every 10 ms; polling at 5 ms keeps timestamps tight
constexpr uint64_t k_imu_late_us = 10000ull;
constexpr size_t k_imu_uart_rx_bytes = 1024u;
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
// Both wheels follow one trapezoid profile (wheel distance), each with its own sign: a spin is left back, right
// forward (CCW seen from above) or the reverse; a straight is both the same way. No heading control: the IMU only
// watches, so the results show the raw odometry errors.
enum class move_kind : uint8_t { spin = 0, straight = 1 };

struct calib_move {
    const char* name;
    move_kind kind;
    float sign_l;
    float sign_r;
    float speed_mps;      // wheel speed
    float accel_mps2;
    float dist_m;         // wheel distance
    bool wait_touch;      // stop after it until touch B7 (time to measure with the tape)
};

constexpr int k_spin_turns = 4;
constexpr float k_spin_wheel_m = static_cast<float>(k_spin_turns) * core::k_pi * geometry::wheel_track_m;
constexpr float k_straight_m = 1.0f;

constexpr calib_move k_moves[] = {
    {"spinCCW", move_kind::spin, -1.0f, 1.0f, 0.15f, 0.5f, k_spin_wheel_m, false},
    {"spinCW", move_kind::spin, 1.0f, -1.0f, 0.15f, 0.5f, k_spin_wheel_m, true},
    {"fwd", move_kind::straight, 1.0f, 1.0f, 0.30f, 0.5f, k_straight_m, true},
    {"back", move_kind::straight, -1.0f, -1.0f, 0.30f, 0.5f, k_straight_m, true},
};
constexpr uint32_t k_move_count = sizeof(k_moves) / sizeof(k_moves[0]);
constexpr uint64_t k_settle_us = 500000ull;      // target 0 after the profile, robot comes to rest
constexpr uint64_t k_rest_us = 1500000ull;       // still before the next move (IMU yaw at rest is the reference)
constexpr uint64_t k_first_rest_us = 2000000ull;
constexpr float k_no_slew_duty_per_s = 1000.0f;  // wheel_pi owns the voltage; no extra filter in the driver

enum class bench_phase : uint8_t { waiting = 0, move = 1, settle = 2, rest = 3, wait_touch = 4, done = 5, halted = 6 };

struct profile_point {
    float speed_mps;   // >= 0
    float pos_m;       // >= 0
    bool finished;
};

// Trapezoid (or triangle if dist is too short to reach speed) at time t since the move started.
profile_point profile_at(float speed_mps, float accel_mps2, float dist_m, float t_s) {
    float v_peak = speed_mps;
    float t_acc = v_peak / accel_mps2;
    float d_acc = 0.5f * accel_mps2 * t_acc * t_acc;
    if (2.0f * d_acc > dist_m) {
        v_peak = std::sqrt(accel_mps2 * dist_m);
        t_acc = v_peak / accel_mps2;
        d_acc = 0.5f * dist_m;
    }
    const float t_cruise = (dist_m - 2.0f * d_acc) / v_peak;
    const float t_end = 2.0f * t_acc + t_cruise;
    if (t_s <= 0.0f) return {0.0f, 0.0f, false};
    if (t_s < t_acc) return {accel_mps2 * t_s, 0.5f * accel_mps2 * t_s * t_s, false};
    if (t_s < t_acc + t_cruise) return {v_peak, d_acc + v_peak * (t_s - t_acc), false};
    if (t_s < t_end) {
        const float tr = t_end - t_s;
        return {accel_mps2 * tr, dist_m - 0.5f * accel_mps2 * tr * tr, false};
    }
    return {0.0f, dist_m, true};
}

perabot::control::wheel_pi_gains wheel_gains() {
    perabot::control::wheel_pi_gains g{};
    g.kp = tuning::wheel_pi_kp;
    g.ki = tuning::wheel_pi_ki;
    g.ks_v = tuning::wheel_ff_ks;
    g.kv_v_per_mps = tuning::wheel_ff_kv;
    g.ka_v_per_mps2 = tuning::wheel_ff_ka;
    g.max_volts = tuning::motor_rail_volts;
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
hal::EspUartSource s_imu_uart;
drivers::expander_driver s_expander;
drivers::motor_driver s_motors;
drivers::encoders_driver s_encoders;
drivers::imu_driver s_imu;
perabot::control::wheel_pi s_pi_left;
perabot::control::wheel_pi s_pi_right;

core::mailbox<core::dir_request> s_dir_req;
core::mailbox<core::dir_applied> s_dir_applied;
core::mailbox<core::imu_sample> s_imu_mbox;
std::atomic<bool> s_stby_want{false};
std::atomic<bool> s_start_request{false};
TaskHandle_t s_sensor_io_handle = nullptr;

core::telem_channel s_ch_ctrl{core::task_id::task_ctrl};
core::telem_channel s_ch_io{core::task_id::task_sensor_io};
core::telem_channel s_ch_imu{core::task_id::task_imu};
core::telem_channel s_ch_telem{core::task_id::task_telem};
core::telem_channel* const s_channels[] = {&s_ch_ctrl, &s_ch_io, &s_ch_imu, &s_ch_telem};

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

constexpr float k_m_per_count_l = core::k_pi * geometry::wheel_diameter_left_m / geometry::encoder_cpr_left;
constexpr float k_m_per_count_r = core::k_pi * geometry::wheel_diameter_right_m / geometry::encoder_cpr_right;

int32_t tenths(float x) { return static_cast<int32_t>(std::lround(x * 10.0f)); }

// "+123.4" from tenths, for the 48-byte summary lines (no %f in them).
void fmt_tenths(char* buf, size_t n, int32_t t) {
    std::snprintf(buf, n, "%c%" PRId32 ".%" PRId32, t < 0 ? '-' : '+', std::abs(t) / 10, std::abs(t) % 10);
}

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
    float start_yaw_rad = 0.0f;
    core::imu_sample imu{};
    s_pi_left.set_gains(wheel_gains());
    s_pi_right.set_gains(wheel_gains());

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
        core::imu_sample fresh{};
        if (s_imu_mbox.read(fresh)) imu = fresh;

        if (ph != bench_phase::halted && gpio_get_level(static_cast<gpio_num_t>(pins::abort_btn_gpio)) == 0) {
            halt(now_us, "ABORT button: motors off, STBY low");
        }

        // ---- sequencer
        const bool touched = s_start_request.exchange(false);
        if ((ph == bench_phase::waiting || ph == bench_phase::done) && touched) {
            ph = bench_phase::rest;
            move_idx = 0u;
            phase_start_us = now_us;
            rest_us = k_first_rest_us;  // STBY settles, the robot is still
            s_stby_want.store(true);
            xTaskNotifyGive(s_sensor_io_handle);
            (void)s_ch_ctrl.push_text(now_us, "START: 2 spins x4 turns, then 1 m fwd");
        }
        if (ph == bench_phase::wait_touch && touched) {
            ph = bench_phase::rest;
            phase_start_us = now_us;
            rest_us = k_first_rest_us;  // hands off the robot before it moves
            (void)s_ch_ctrl.push_text(now_us, "touch: next move in 2 s, hands off");
        }
        if (ph == bench_phase::rest && now_us - phase_start_us >= rest_us) {
            rest_us = k_rest_us;
            if (move_idx < k_move_count) {
                s_pi_left.reset();
                s_pi_right.reset();
                ph = bench_phase::move;
                phase_start_us = now_us;
                move_start_us = now_us;
                start_count_l = ws.left_count;
                start_count_r = ws.right_count;
                start_yaw_rad = imu.yaw_rad;
                const calib_move& m = k_moves[move_idx];
                char line[core::k_telem_text_max];
                std::snprintf(line, sizeof(line), "m%" PRIu32 " %s %d mm per wheel", move_idx + 1u, m.name,
                              static_cast<int>(std::lround(m.dist_m * 1000.0f)));
                (void)s_ch_ctrl.push_text(now_us, line);
            } else {
                ph = bench_phase::done;
                s_stby_want.store(false);
                xTaskNotifyGive(s_sensor_io_handle);
                (void)s_ch_ctrl.push_text(now_us, "DONE: measure the return, touch repeats");
            }
        }

        // ---- profile
        const calib_move& mv = k_moves[(move_idx < k_move_count) ? move_idx : k_move_count - 1u];
        const float t_move_s = static_cast<float>(now_us - move_start_us) * 1e-6f;
        float target_mps = 0.0f;
        float target_pos_m = 0.0f;
        if (ph == bench_phase::move || ph == bench_phase::settle) {
            const profile_point p = profile_at(mv.speed_mps, mv.accel_mps2, mv.dist_m, t_move_s);
            target_pos_m = p.pos_m;
            if (ph == bench_phase::move) target_mps = p.speed_mps;
            if (ph == bench_phase::move && p.finished) {
                ph = bench_phase::settle;
                phase_start_us = now_us;
            }
        }
        const float pos_l_m = static_cast<float>(ws.left_count - start_count_l) * k_m_per_count_l;
        const float pos_r_m = static_cast<float>(ws.right_count - start_count_r) * k_m_per_count_r;
        const float tgt_l = mv.sign_l * target_mps;
        const float tgt_r = mv.sign_r * target_mps;

        // ---- wheel loops: only while the profile runs
        float volts_l = 0.0f;
        float volts_r = 0.0f;
        if (ph == bench_phase::move) {
            volts_l = s_pi_left.step(tgt_l, ws.left_speed_mps, pos_l_m, dt_s);
            volts_r = s_pi_right.step(tgt_r, ws.right_speed_mps, pos_r_m, dt_s);
        } else {
            s_pi_left.reset();
            s_pi_right.reset();
        }

        // ---- motors
        drivers::motor_step_output out{};
        if (ph != bench_phase::halted) {
            core::wheel_target target{};
            target.issue_time_us = now_us;
            target.left_speed_mps = tgt_l;
            target.right_speed_mps = tgt_r;
            out = s_motors.apply_wheel_targets(target, volts_l, volts_r, dt_s, now_us, s_pi_left.is_frozen(),
                                               s_pi_right.is_frozen());
            if (out.dir_pending_left || out.dir_pending_right) xTaskNotifyGive(s_sensor_io_handle);
            s_motors.step(now_us);
            if (out.dir_timeout_fault || s_motors.health().state == core::health_state::health_failed) {
                halt(now_us, "FAULT: direction handshake timed out (>20 ms)");
            }
        }

        // ---- one record per tick while the sequence runs (rest and waits too: IMU drift at standstill)
        if (ph == bench_phase::move || ph == bench_phase::settle || ph == bench_phase::rest ||
            ph == bench_phase::wait_touch) {
            core::telem_calib_sample c{};
            c.move = static_cast<uint16_t>((ph == bench_phase::move || ph == bench_phase::settle) ? move_idx + 1u
                                                                                                  : move_idx);
            c.phase = static_cast<uint8_t>(ph);
            c.kind = static_cast<uint8_t>(mv.kind);
            c.t_move_us = static_cast<uint32_t>(now_us - move_start_us);
            c.target_mps = target_mps;
            c.target_pos_m = target_pos_m;
            c.pos_left_m = pos_l_m;
            c.pos_right_m = pos_r_m;
            c.speed_left_mps = ws.left_speed_mps;
            c.speed_right_mps = ws.right_speed_mps;
            c.volts_left = volts_l;
            c.volts_right = volts_r;
            c.imu_yaw_rad = imu.yaw_rad;
            c.imu_seq = imu.seq;
            (void)s_ch_ctrl.push(now_us, core::telem_record_type::calib_sample, &c, sizeof(c));
        }

        // ---- end of settle: summary line, then rest or wait for the tape measurement
        if (ph == bench_phase::settle && now_us - phase_start_us >= k_settle_us) {
            const float dyaw_deg = (imu.yaw_rad - start_yaw_rad) * core::k_rad_to_deg;
            char yaw[32];
            char dl[32];
            char dr[32];
            fmt_tenths(yaw, sizeof(yaw), tenths(dyaw_deg));
            fmt_tenths(dl, sizeof(dl), tenths(pos_l_m * 1000.0f));
            fmt_tenths(dr, sizeof(dr), tenths(pos_r_m * 1000.0f));
            char line[160];  // worst case for the compiler; real lines are < 47 chars (push_text keeps 47)
            if (mv.kind == move_kind::spin) {
                // Effective track: wheel distance difference / IMU turn (both wheels at the nominal m/count).
                const float dyaw = imu.yaw_rad - start_yaw_rad;
                const float track_mm = (std::fabs(dyaw) > 0.1f) ? 1000.0f * (pos_r_m - pos_l_m) / dyaw : 0.0f;
                std::snprintf(line, sizeof(line), "m%" PRIu32 " yaw %s L %s R %s trk %d", move_idx + 1u, yaw, dl, dr,
                              static_cast<int>(std::lround(track_mm)));
            } else {
                std::snprintf(line, sizeof(line), "m%" PRIu32 " yaw %s deg L %s R %s mm", move_idx + 1u, yaw, dl, dr);
            }
            (void)s_ch_ctrl.push_text(now_us, line);
            phase_start_us = now_us;
            if (mv.wait_touch) {
                ph = bench_phase::wait_touch;
                (void)s_ch_ctrl.push_text(now_us, mv.kind == move_kind::straight && mv.sign_l > 0.0f
                                                      ? "MEASURE fwd distance, then touch B7"
                                                      : "stopped: touch B7 for the next move");
            } else {
                ph = bench_phase::rest;
            }
            ++move_idx;
        }

        // ---- live plot in telem_rx.py (100 Hz)
        if (++tick % tuning::telem_ctrl_decimation == 0u) {
            core::telem_ctrl_snapshot s{};
            s.target_left_mps = tgt_l;
            s.target_right_mps = tgt_r;
            s.meas_left_mps = ws.left_speed_mps;
            s.meas_right_mps = ws.right_speed_mps;
            s.duty_left = out.left_duty01;
            s.duty_right = out.right_duty01;
            s.yaw_rad = imu.yaw_rad;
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
    s_imu.set_calibration(0.0f, 0.0f, geometry::imu_yaw_sign);  // CCW positive; the bench re-checks it
    s_imu_uart.flush();

    TickType_t wake = xTaskGetTickCount();
    uint64_t prev_us = s_clock.now_us();
    loop_window win{};
    win.window_start_us = prev_us;

    for (;;) {
        (void)xTaskDelayUntil(&wake, ticks_at_least_one(k_imu_period_ms));
        const uint64_t now_us = s_clock.now_us();
        const uint64_t period_us = now_us - prev_us;
        prev_us = now_us;

        s_imu.step(now_us);

        win.record(period_us, k_imu_period_ms * 1000ull, k_imu_late_us, s_clock.now_us() - now_us);
        if (win.due(now_us)) {
            push_health(s_ch_imu, now_us, s_imu.health());
            win.publish(now_us, s_ch_imu);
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
        case core::task_id::task_imu: return "IMU";
        case core::task_id::task_telem: return "TELEM";
        default: return "?";
    }
}

const char* device_name(uint8_t id) {
    switch (static_cast<core::device_id>(id)) {
        case core::device_id::dev_motors: return "motors";
        case core::device_id::dev_encoders: return "encoders";
        case core::device_id::dev_expander: return "expander";
        case core::device_id::dev_imu: return "imu";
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
    s_imu_mbox.set_critical_hooks(crit_enter, crit_exit, &s_mux);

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
        ESP_LOGI(k_tag, "competition build: radio not built in. UART summaries only (no calib_fit.py data).");
#endif
    }
    ESP_LOGI(k_tag, "Odometry calibration bench: %u moves, track %.1f mm, wheels L %.2f R %.2f mm, IMU sign %+.0f. "
             "Touch B7 to start.", static_cast<unsigned>(k_move_count),
             static_cast<double>(geometry::wheel_track_m * 1000.0f),
             static_cast<double>(geometry::wheel_diameter_left_m * 1000.0f),
             static_cast<double>(geometry::wheel_diameter_right_m * 1000.0f),
             static_cast<double>(geometry::imu_yaw_sign));
    ESP_LOGI(k_tag, "Summary per move: yaw change (IMU, deg), L / R wheel distance (mm), spins: effective track (mm)");

    // SENSOR_IO first so its handle exists before CTRL can notify it.
    (void)xTaskCreatePinnedToCore(sensor_io_task, "SENSOR_IO", timing::stack_bytes_sensor_io, nullptr,
                                  timing::prio_sensor_io, &s_sensor_io_handle, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(imu_task, "IMU", timing::stack_bytes_imu, nullptr, timing::prio_imu, nullptr,
                                  timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(telem_task, "TELEM", timing::stack_bytes_telem, nullptr, timing::prio_telem,
                                  nullptr, timing::core_io_and_mission);
    (void)xTaskCreatePinnedToCore(ctrl_task, "CTRL", timing::stack_bytes_ctrl, nullptr, timing::prio_ctrl, nullptr,
                                  timing::core_ctrl);
}
