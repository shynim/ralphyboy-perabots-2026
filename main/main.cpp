// L2 step 5b: path bench. The Trial 1 control chain on paths: encoders + IMU -> pose_estimator -> follow_path
// (path_follower tracker: lookahead pursuit, corner / goal speed limits, stop + turn on the spot at corners > 30 deg)
// -> wheel targets -> wheel_pi x2 -> motors.
// ROBOT ON THE FLOOR, ~1.3 m x 0.5 m clear. Paths are relative to where the robot stands when you touch B7
// (x = straight ahead, y = to its left). Tape each one on the floor. ABORT (GPIO0) stops everything.
//
// Sequence (it stops after each path so you can measure; touch B7 to go on):
//   P1  L:       0.6 m ahead, 90 deg left corner, 0.4 m on                        -> goal (0.60, 0.40)
//   P2  dogleg:  0.25 m, 45 deg out to y 0.20, 0.30 m along, 45 deg back, 0.25 m  -> goal (1.20, 0.00)
//   P3  replan:  starts on a 1.2 m straight; 0.40 m in it gets a new path with a 0.15 m sidestep
//                (0.50, 0) -> (0.65, 0.15) -> (1.20, 0.15)                         -> goal (1.20, 0.15)
// Check: python tools/path_check.py --plot
//
// CTRL (core 1, 5 ms): encoders, IMU mailbox -> pose_estimator -> primitives -> wheel_pi -> motor_driver; one path
//   record per tick and a summary line per path (end error vs the goal in the start frame, worst cross-track).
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
#include "pose_estimator.h"
#include "primitives.h"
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

constexpr const char* k_tag = "l2_path";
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
enum class step_kind : uint8_t { drive = 0, turn = 1, path = 2 };

struct bench_step {
    const char* name;
    step_kind kind;
    float amount;        // drive: metres (signed); turn: degrees (signed, turned that way); path: k_paths index
    const char* prompt;  // after the step: stop and wait for touch B7 with this text; nullptr = go on
};

constexpr float k_drive_mps = 0.30f;

// Paths in the start frame (x ahead, y left), metres. Mirrored in tools/path_check.py.
struct path_template {
    const float* x;
    const float* y;
    uint8_t n;
    float replan_at_m;           // > 0: after this far along x, switch to the replan path
};
constexpr float k_l_x[] = {0.0f, 0.60f, 0.60f};
constexpr float k_l_y[] = {0.0f, 0.0f, 0.40f};
constexpr float k_dog_x[] = {0.0f, 0.25f, 0.45f, 0.75f, 0.95f, 1.20f};
constexpr float k_dog_y[] = {0.0f, 0.0f, 0.20f, 0.20f, 0.0f, 0.0f};
constexpr float k_straight_x[] = {0.0f, 1.20f};  // expanded to 2.5 cm points (like A* cells) when it starts
constexpr float k_straight_y[] = {0.0f, 0.0f};
constexpr float k_side_x[] = {0.40f, 0.50f, 0.65f, 1.20f};
constexpr float k_side_y[] = {0.0f, 0.0f, 0.15f, 0.15f};
constexpr path_template k_paths[] = {
    {k_l_x, k_l_y, 3u, 0.0f},
    {k_dog_x, k_dog_y, 6u, 0.0f},
    {k_straight_x, k_straight_y, 2u, 0.40f},
};
constexpr path_template k_replan_path = {k_side_x, k_side_y, 4u, 0.0f};
constexpr float k_point_step_m = 0.025f;
constexpr uint64_t k_path_timeout_us = 30000000ull;

constexpr bench_step k_steps[] = {
    {"P1 L", step_kind::path, 0.0f, "MEASURE end vs goal mark, place for P2, touch"},
    {"P2 dogleg", step_kind::path, 1.0f, "MEASURE end vs goal mark, place for P3, touch"},
    {"P3 replan", step_kind::path, 2.0f, "MEASURE end vs goal mark (1.20, 0.15)"},
};
constexpr uint32_t k_step_count = sizeof(k_steps) / sizeof(k_steps[0]);
constexpr uint64_t k_rest_us = 300000ull;        // between steps that do not wait
constexpr uint64_t k_first_rest_us = 2000000ull; // after a touch: hands off before it moves
constexpr float k_no_slew_duty_per_s = 1000.0f;  // wheel_pi owns the voltage; no extra filter in the driver

enum class bench_phase : uint8_t { waiting = 0, run = 1, rest = 2, wait_touch = 3, done = 4, halted = 5 };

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

perabot::control::primitive_config primitive_cfg() {
    perabot::control::primitive_config c{};
    c.track_width_m = geometry::wheel_track_m;
    c.max_linear_mps = tuning::max_wheel_speed_mps;
    c.max_angular_radps = tuning::max_turn_rate_radps;
    c.linear_accel_mps2 = tuning::max_accel_mps2;
    c.angular_accel_radps2 = tuning::turn_accel_radps2;
    c.dist_tolerance_m = tuning::path_goal_tol_m;
    c.yaw_tolerance_rad = tuning::turn_heading_tol_rad;
    c.lookahead_m = tuning::pursuit_lookahead_max_m;
    c.default_timeout_us = 15000000ull;
    c.heading_kp_per_s = tuning::heading_kp_per_s;
    c.max_heading_corr_radps = tuning::max_heading_corr_radps;
    c.settle_s = tuning::primitive_settle_s;
    c.finish_timeout_s = tuning::primitive_finish_timeout_s;
    c.line_kp_rad_per_m = tuning::line_kp_rad_per_m;
    c.max_line_corr_rad = tuning::max_line_corr_rad;
    c.path_lookahead_min_m = tuning::pursuit_lookahead_min_m;
    c.max_lat_accel_mps2 = tuning::path_max_lat_accel_mps2;
    c.path_goal_gain_per_s = tuning::path_goal_gain_per_s;
    c.path_sharp_corner_rad = tuning::path_sharp_corner_rad;
    return c;
}

// World-frame path from a template: rotate / shift by the start pose; straight segments longer than
// k_point_step_m are cut into points (what A* hands over). The tracker copies it, so one buffer is enough.
float s_path_x[tuning::max_path_points];
float s_path_y[tuning::max_path_points];

size_t build_path(const path_template& t, const core::pose& start) {
    const float c = std::cos(start.angle_rad);
    const float sn = std::sin(start.angle_rad);
    size_t n = 0u;
    for (uint8_t i = 0u; i < t.n; ++i) {
        const uint32_t parts =
            (i == 0u) ? 1u
                      : static_cast<uint32_t>(std::ceil(std::hypot(t.x[i] - t.x[i - 1u], t.y[i] - t.y[i - 1u]) /
                                                        (k_point_step_m * 1.0001f)));
        for (uint32_t k = 1u; k <= parts && n < tuning::max_path_points; ++k) {
            const float f = static_cast<float>(k) / static_cast<float>(parts);
            const float lx = (i == 0u) ? t.x[0] : t.x[i - 1u] + f * (t.x[i] - t.x[i - 1u]);
            const float ly = (i == 0u) ? t.y[0] : t.y[i - 1u] + f * (t.y[i] - t.y[i - 1u]);
            s_path_x[n] = start.x_m + c * lx - sn * ly;
            s_path_y[n] = start.y_m + sn * lx + c * ly;
            ++n;
        }
    }
    return n;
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
perabot::control::primitives s_prim;
perabot::estimation::pose_estimator s_est;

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
    uint32_t step_idx = 0u;       // index of the current or next step
    uint64_t phase_start_us = 0ull;
    uint64_t rest_us = k_rest_us;
    uint64_t step_start_us = 0ull;
    core::pose start_pose{};
    float turned_rad = 0.0f;  // summed tick by tick: a 3600 deg spin does not wrap away
    bool replanned = false;
    float max_cross_m = 0.0f;
    core::pose path_goal{};   // world frame, for the summary
    float prev_yaw_rad = 0.0f;
    core::imu_sample imu{};
    s_pi_left.set_gains(wheel_gains());
    s_pi_right.set_gains(wheel_gains());
    s_prim.set_config(primitive_cfg());
    s_est.init(core::pose{}, geometry::wheel_track_m, 0.0f, 0.0f);
    s_est.set_wheel_scale(k_m_per_count_l, k_m_per_count_r);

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
        if (now_us - imu.timestamp_us > timing::stale_imu_us) imu.status = core::sample_status::stale;
        const core::pose pose = s_est.step(dt_s, ws, imu, nullptr, now_us);
        turned_rad += core::wrap_angle_rad(pose.angle_rad - prev_yaw_rad);
        prev_yaw_rad = pose.angle_rad;

        if (ph != bench_phase::halted && gpio_get_level(static_cast<gpio_num_t>(pins::abort_btn_gpio)) == 0) {
            halt(now_us, "ABORT button: motors off, STBY low");
        }

        // ---- sequencer
        const bool touched = s_start_request.exchange(false);
        if ((ph == bench_phase::waiting || ph == bench_phase::done) && touched) {
            ph = bench_phase::rest;
            step_idx = 0u;
            phase_start_us = now_us;
            rest_us = k_first_rest_us;
            s_stby_want.store(true);
            xTaskNotifyGive(s_sensor_io_handle);
            (void)s_ch_ctrl.push_text(now_us, "START: P1 L, P2 dogleg, P3 replan");
        }
        if (ph == bench_phase::wait_touch && touched) {
            ph = bench_phase::rest;
            phase_start_us = now_us;
            rest_us = k_first_rest_us;
            (void)s_ch_ctrl.push_text(now_us, "touch: next step in 2 s, hands off");
        }
        if (ph == bench_phase::rest && now_us - phase_start_us >= rest_us) {
            rest_us = k_rest_us;
            if (step_idx < k_step_count) {
                const bench_step& st = k_steps[step_idx];
                start_pose = pose;
                turned_rad = 0.0f;
                replanned = false;
                max_cross_m = 0.0f;
                if (st.kind == step_kind::path) {
                    const path_template& t = k_paths[static_cast<size_t>(st.amount)];
                    const size_t n = build_path(t, pose);
                    path_goal.x_m = s_path_x[n - 1u];
                    path_goal.y_m = s_path_y[n - 1u];
                    s_prim.start_follow_path(s_path_x, s_path_y, n, k_drive_mps, now_us, k_path_timeout_us);
                } else if (st.kind == step_kind::drive) {
                    s_prim.start_drive_distance(pose, st.amount, k_drive_mps, now_us);
                } else {
                    // Timeout: profile time + 10 s (the 10-turn spin takes ~32 s).
                    const float t_s = std::fabs(st.amount * core::k_deg_to_rad) / tuning::max_turn_rate_radps + 10.0f;
                    s_prim.start_turn_by(pose, st.amount * core::k_deg_to_rad, tuning::max_turn_rate_radps, now_us,
                                         static_cast<uint64_t>(t_s * 1.0e6f));
                }
                s_pi_left.reset();
                s_pi_right.reset();
                ph = bench_phase::run;
                phase_start_us = now_us;
                step_start_us = now_us;
                char line[core::k_telem_text_max];
                std::snprintf(line, sizeof(line), "s%" PRIu32 " %s", step_idx + 1u, st.name);
                (void)s_ch_ctrl.push_text(now_us, line);
            } else {
                ph = bench_phase::done;
                s_stby_want.store(false);
                xTaskNotifyGive(s_sensor_io_handle);
                (void)s_ch_ctrl.push_text(now_us, "DONE: touch repeats everything");
            }
        }

        // ---- primitive -> wheel targets -> wheel loops (only while a step runs)
        const bench_step& cur = k_steps[(step_idx < k_step_count) ? step_idx : k_step_count - 1u];
        perabot::control::primitive_output po{};
        if (ph == bench_phase::run) {
            // P3: a "new plan" arrives once the robot is replan_at_m along the start line.
            if (cur.kind == step_kind::path && !replanned) {
                const path_template& t = k_paths[static_cast<size_t>(cur.amount)];
                const float along = (pose.x_m - start_pose.x_m) * std::cos(start_pose.angle_rad) +
                                    (pose.y_m - start_pose.y_m) * std::sin(start_pose.angle_rad);
                if (t.replan_at_m > 0.0f && along >= t.replan_at_m) {
                    const size_t n = build_path(k_replan_path, start_pose);
                    path_goal.x_m = s_path_x[n - 1u];
                    path_goal.y_m = s_path_y[n - 1u];
                    s_prim.update_path(s_path_x, s_path_y, n);
                    replanned = true;
                    (void)s_ch_ctrl.push_text(now_us, "replan: new path with a sidestep");
                }
            }
            po = s_prim.step(pose, dt_s, now_us);
            if (cur.kind == step_kind::path) {
                max_cross_m = std::fmax(max_cross_m, std::fabs(s_prim.path_track().cross_track_m));
            }
        }
        const bool running = (ph == bench_phase::run) && po.status == perabot::control::primitive_status::running;
        const float tgt_l = running ? po.target.left_speed_mps : 0.0f;
        const float tgt_r = running ? po.target.right_speed_mps : 0.0f;
        const float pos_l_m = static_cast<float>(ws.left_count) * k_m_per_count_l;
        const float pos_r_m = static_cast<float>(ws.right_count) * k_m_per_count_r;
        float volts_l = 0.0f;
        float volts_r = 0.0f;
        if (running) {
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

        // ---- one record per tick while the sequence runs
        if ((ph == bench_phase::run || ph == bench_phase::rest || ph == bench_phase::wait_touch) &&
            cur.kind == step_kind::path) {
            const perabot::control::path_track_output& tr = s_prim.path_track();
            core::telem_path_sample m{};
            m.step = static_cast<uint16_t>(ph == bench_phase::run ? step_idx + 1u : step_idx);
            m.phase = static_cast<uint8_t>(ph);
            m.limit = static_cast<uint8_t>(static_cast<uint8_t>(tr.limit) | (replanned ? 0x80u : 0u));
            m.t_step_us = static_cast<uint32_t>(now_us - step_start_us);
            m.x_m = pose.x_m;
            m.y_m = pose.y_m;
            m.yaw_rad = pose.angle_rad;
            m.cross_track_m = tr.cross_track_m;
            m.remaining_m = tr.remaining_m;
            m.vx_mps = running ? s_prim.twist_vx_mps() : 0.0f;
            m.omega_radps = running ? s_prim.twist_omega_radps() : 0.0f;
            m.carrot_x_m = tr.carrot_x_m;
            m.carrot_y_m = tr.carrot_y_m;
            m.speed_limit_mps = tr.speed_limit_mps;
            (void)s_ch_ctrl.push(now_us, core::telem_record_type::path_sample, &m, sizeof(m));
        } else if (ph == bench_phase::run || ph == bench_phase::rest || ph == bench_phase::wait_touch) {
            core::telem_motion_sample m{};
            m.step = static_cast<uint16_t>(ph == bench_phase::run ? step_idx + 1u : step_idx);
            m.phase = static_cast<uint8_t>(ph);
            m.kind = static_cast<uint8_t>(cur.kind);
            m.t_step_us = static_cast<uint32_t>(now_us - step_start_us);
            m.x_m = pose.x_m;
            m.y_m = pose.y_m;
            m.yaw_rad = pose.angle_rad;
            m.ref_yaw_rad = s_prim.reference_yaw_rad();
            m.vx_mps = running ? s_prim.twist_vx_mps() : 0.0f;
            m.omega_radps = running ? s_prim.twist_omega_radps() : 0.0f;
            m.target_left_mps = tgt_l;
            m.target_right_mps = tgt_r;
            m.volts_left = volts_l;
            m.volts_right = volts_r;
            (void)s_ch_ctrl.push(now_us, core::telem_record_type::motion_sample, &m, sizeof(m));
        }

        // ---- step finished: summary in the step's own frame, then rest or wait for a measurement
        if (ph == bench_phase::run && !running) {
            const float dx = pose.x_m - start_pose.x_m;
            const float dy = pose.y_m - start_pose.y_m;
            const float c0 = std::cos(start_pose.angle_rad);
            const float s0 = std::sin(start_pose.angle_rad);
            const float along = dx * c0 + dy * s0;
            const float side = -dx * s0 + dy * c0;
            const float dyaw_deg = core::wrap_angle_rad(pose.angle_rad - start_pose.angle_rad) * core::k_rad_to_deg;
            char a[32];
            char b[32];
            char c[32];
            char line[160];  // worst case for the compiler; real lines are < 47 chars (push_text keeps 47)
            const char* st = (po.status == perabot::control::primitive_status::completed) ? "ok" : "TIMEOUT";
            if (cur.kind == step_kind::path) {
                // End error vs the goal in the start frame (+ = past it / left of it), robot's own estimate.
                const float ex = pose.x_m - path_goal.x_m;
                const float ey = pose.y_m - path_goal.y_m;
                fmt_tenths(a, sizeof(a), tenths((ex * c0 + ey * s0) * 1000.0f));
                fmt_tenths(b, sizeof(b), tenths((-ex * s0 + ey * c0) * 1000.0f));
                fmt_tenths(c, sizeof(c), tenths(max_cross_m * 1000.0f));
                std::snprintf(line, sizeof(line), "s%" PRIu32 " end %s %s mm, cross max %s %s", step_idx + 1u, a, b, c,
                              st);
                (void)along;
                (void)side;
                (void)dyaw_deg;
            } else if (cur.kind == step_kind::drive) {
                fmt_tenths(a, sizeof(a), tenths(along * 1000.0f));
                fmt_tenths(b, sizeof(b), tenths(side * 1000.0f));
                fmt_tenths(c, sizeof(c), tenths(dyaw_deg));
                std::snprintf(line, sizeof(line), "s%" PRIu32 " drv %s side %s yaw %s %s", step_idx + 1u, a, b, c, st);
            } else {
                // Turned angle (summed per tick, so whole turns count) and its error vs the command.
                const float turned = turned_rad * core::k_rad_to_deg;
                fmt_tenths(a, sizeof(a), tenths(turned));
                fmt_tenths(b, sizeof(b), tenths(turned - cur.amount));
                std::snprintf(line, sizeof(line), "s%" PRIu32 " turn %s err %s deg %s", step_idx + 1u, a, b, st);
            }
            (void)s_ch_ctrl.push_text(now_us, line);
            phase_start_us = now_us;
            if (cur.prompt != nullptr) {
                ph = bench_phase::wait_touch;
                (void)s_ch_ctrl.push_text(now_us, cur.prompt);
            } else {
                ph = bench_phase::rest;
            }
            ++step_idx;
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
            s.x_m = pose.x_m;
            s.y_m = pose.y_m;
            s.yaw_rad = pose.angle_rad;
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
        ESP_LOGI(k_tag, "competition build: radio not built in. UART summaries only (no path_check.py data).");
#endif
    }
    ESP_LOGI(k_tag, "Path bench: %u paths at %.2f m/s, lookahead %.0f-%.0f mm, corners > %.0f deg stop + turn. Touch B7.",
             static_cast<unsigned>(k_step_count), static_cast<double>(k_drive_mps),
             static_cast<double>(tuning::pursuit_lookahead_min_m * 1000.0f),
             static_cast<double>(tuning::pursuit_lookahead_max_m * 1000.0f),
             static_cast<double>(tuning::path_sharp_corner_rad * core::k_rad_to_deg));
    ESP_LOGI(k_tag, "Summary per path: end error vs goal mm (along, left) in the start frame + worst cross-track");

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
